# slam

KITTI 07 LiDAR-only batch prototype. RegistrationOptimizer uses RegistrationFactor for GICP with rematching. Consecutive scans start from the previous motion. Every fifth frame searches earlier poses within 10 m and at least 80 m of travel away. Bidirectional overlap and cycle checks filter loops. Three batch solves start from identical odometry and share the same accepted loop pairs. The baseline uses BetweenFactor<Pose3> with heuristic noise and Huber loss on loops. The direct graph freezes GICP correspondences at each pairwise estimate with a 2 m gate and uses binary RegistrationFactor edges, without the baseline Huber loss. The third graph adds multi-view planes to the direct graph. All use a pose prior on frame zero. Proximity search relies on small drift. This run only covers sequence 07.

SmartGeometryFactor is vendored from gtsam_points d5a114008. Each window uses five scans spaced two frames apart and shares one endpoint with the next window. Group points within 30 m in 3 m cells of the first scan frame using odometry. Require at least three views, 15 points, smallest covariance eigenvalue below 0.0025 m² and middle eigenvalue above 0.15 m². Use up to 16 cells per window. Scale each plane by 500 times its point count to convert mean squared thickness into a weighted sum. The scale is heuristic and the same raw data contributes to both costs. Associations remain fixed during batch optimization.

Run from this folder in the original workspace. Set P to the Pixi prefix, D to the gtsam_points_registration source and B to its matching RegistrationFactor-enabled build if relocated. The tested build uses GTSAM RegistrationFactor 56a04e01f. Input is PointCloudCPU cache with 0.75 m sampling and 20-neighbor covariances.

```sh
export ROOT=$(cd .. && pwd)
bash build.sh
# Skip preparation if the sequence is already cached.
mkdir -p "$ROOT/build/kitti/cache"
build/prepare_kitti "$ROOT/build/datasets/kitti-odometry/dataset/sequences/07/velodyne" "$ROOT/build/kitti/cache"
mkdir -p build/replay
cd build/replay
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ../slam "$ROOT/build/kitti/cache" 1101
"$ROOT/.pixi/envs/default/bin/python" ../../evaluate.py "$ROOT/build/kitti/cache" "$ROOT/build/datasets/kitti-odometry/dataset"
PYTHONPATH="$ROOT/build/registration-check/vidlib" ~/.local/share/uv/python/cpython-3.12-linux-x86_64-gnu/bin/python ../../plot.py
```

Each run replaces outputs in the current directory. Poses are row-major 3x4 transforms from scan to initial LiDAR frame. Evaluation converts KITTI camera poses to LiDAR and fits a rigid transform without scaling for ATE. Ground truth is used only after tracking. The PLY keeps one point per 0.35 m voxel after a 40 m range cut. Top view places positive x right and positive y up.

## Iridescence replay

Run `./view.sh` from the slam folder in a desktop or WSLg session. The viewer uses the existing KITTI 07 cache and build/replay results. Override CACHE and RESULTS with absolute paths if needed. Set V to an Iridescence environment with a C++17 compiler, Eigen, GLFW and Iridescence (tested with 1.1.3 in the demo Pixi environment). The estimator can run independently of the viewer. Use `./view.sh --test` for a hidden render check on a working display. It writes overview.png and follow.png to the results folder. Adjust Map px, Scan px and Plane px independently of camera zoom.

The viewer opens on the final frame. Play restarts at frame zero. Scrub the timeline or jump to accepted loop pairs. Follow centers the camera on the sensor. Overview fits the trajectory. The orange, blue and green paths are odometry, registration and registration with planes. Lines are lifted one metre for visibility. Pink arches indicate accepted loops.

The gray-blue map accumulates every fifth scan. Yellow shows the current scan. The map, scan and plane points always use the final combined poses. Trajectory checkboxes only toggle overlays. Plane colors cycle across observations in the most recently completed eight-frame interval. They identify local groups, not persistent landmarks. Playback at 1x targets 10 scans per second. It replays the batch solution and does not run online optimization.
