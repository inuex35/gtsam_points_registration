# LiDAR SLAM with GTSAM

The same scan-to-map frontend supports three experiments. Start with the
bundled five-scan sample to check the build and inspect the output files.

| Mode | What can move after a scan arrives? |
| --- | --- |
| Odometry | Only the incoming pose. Earlier map points stay fixed. |
| [Registration only](#registrationfactor-only-slam) · `--joint` | All poses except frame zero. Point pairs connect scans to the frames that supplied their matches. |
| [Local LiDAR BA](#scan-to-map-frontend-and-local-lidar-bundle-adjustment) · `--ba` | Poses inside the current window. Shared lines and planes constrain relative motion. |

## Quick start

Follow the [RegistrationFactor build instructions](../README.md#build-with-registrationfactor)
first. The SLAM examples need the factor enabled. Run the commands below from
the repository root in a Python environment. The build script expects a C++17
compiler with OpenMP, Eigen, Boost, TBB and GTSAM. Set `P` to the dependency
prefix if it differs from `.pixi/envs/default`. Set `B` to the absolute path
of the CMake build directory if it differs from `build/cpu` or `build/gp-registration`.

```bash
cd slam
python -m pip install -r requirements-map.txt
bash build.sh map
OMP_NUM_THREADS=6 ./run-map.sh --ba 6 2.0 0.05 --cauchy \
  ../data/newer_01 build/example-ba --format newer \
  --neighbors 20 --variance-ratio 0.001 --voxel 0.5
cat build/example-ba/metrics.csv
```

The script runs GICP odometry and local BA separately. Compare `baseline`
with `ba` for final trajectory accuracy. Compare `ba_online` with `ba` to
see how later scans changed earlier estimates. The five scans form one
partial window. The reference poses come from the bundled graph.

For [optional Iridescence replay](#iridescence-replay), run
`RESULTS="$PWD/build/example-ba" ./view.sh --ba` from this folder.

## Short sequence results

![KITTI 07 point cloud and the maximum position revision in each BA window](docs/kitti07.gif)

*KITTI 07, frames 0–99. The bars show the largest translation change among
previously emitted poses in each completed window. Ground truth is used only
for scoring.* [Dataset and license](../README.md#license-and-data)

Position ATE in centimetres, measured as RMS position error after rigid
alignment without scale correction. Lower is better.

| Sequence | Frames | GICP odometry | Registration only | Local BA |
| --- | ---: | ---: | ---: | ---: |
| KITTI 07, 0–99 | 100 | 6.06 | **5.91** | 5.97 |
| KITTI 07, 1050–1100 | 51 | 4.09 | 3.92 | **3.77** |
| nuScenes mini, scene-0553 | 50 | 0.28 | **0.25** | 0.29 |
| TUM RGB-D, freiburg2_xyz | 50 | 1.15 | 1.22 | **0.88** |
| Newer College, bundled feature clouds | 5 | **1.19** | 1.21 | 1.32 |

These measurements predate incremental indexing. Local BA improved on the registration-only graph in two of five runs.
For the first 100 KITTI frames it used 203 MiB peak memory versus 297 MiB
for the registration-only graph. Single-run times were 16.92 s and 18.03 s,
respectively. These short clips test different conditions. In particular,
the nuScenes excerpt is nearly stationary and the KITTI tail starts with
an empty map.

[Download the measurements](docs/short-runs.csv) · ATE is in metres in the
CSV. All methods used the same archived inputs with Cauchy weighting, 20
neighbors, a 0.001 variance ratio and six search threads. BA used six scans
per window, 2 m cells and 0.05 m noise standard deviation. TUM used 0.25 m
cells and 0.01 m noise. The original cache used separate dense and source
sampling. Fresh caches use the same samples for both, so the quick start
will give different numbers.

## Scan-to-map frontend and local LiDAR bundle adjustment

The three BA arguments are the number of scans per window (at least two), spatial cell width in metres and assumed isotropic point noise standard deviation in metres. Use a fresh result directory. The launcher runs an independent GICP baseline for comparison. To run only the new pipeline on an existing cache:

```sh
mkdir -p build/short-ba
OMP_NUM_THREADS=6 build/scan_map build/map07 100 gicp build/short-ba/ba 20 0.001 --cauchy --ba 6 2.0 0.05
```

1. RegistrationFactor aligns the current scan to the accumulated map. The estimated poses initialize the backend. No registration edges, priors, motion measurements or external plane labels are added to the BA graph.
2. Collect the window's dense points in the first scan frame. Points sharing a cubic cell are provisionally associated. Each cell is modeled by one Gaussian with known isotropic noise and zero to three free principal variances above the noise floor. Select the dimension d by minimum BIC, using 3d - d(d-1)/2 covariance parameters. The common mean cancels. This assumes one feature per cell and independent noise. Cell boundaries can split a surface, and unrelated returns can share a cell.
3. Retain multi-view lines and planes with more than d+1 observations. Add one SmartGeometryFactor per group using local coordinates and scale N / sigma². Associations stay fixed during this solve. Cauchy weighting applies only to the frontend.
4. Test local observability by eliminating each feature's offset and orientation from its point residual Jacobian and checking the rank of the pose information matrix with the first pose held fixed. A deficient window retains the frontend poses. Full numerical rank does not guarantee good conditioning or correct associations.
5. Optimize the smart factors with LM, then express the solution relative to its first pose to preserve the original window anchor. Windows share one boundary frame. The final partial window runs if it contains at least two scans. Update world points and covariances only for the revised window. The shared anchor already belongs to the previous window. The map retains every point. This prototype performs local BA without global loop correction.

The launcher writes `baseline.txt`, `ba_online.txt` (each pose when first emitted), `ba.txt` (revised trajectory), and `ba_windows.csv` (factor counts, rank, optimization status and costs). In `ba.csv`, convergence refers to scan alignment, and frame time includes the map update and any BA solve. Run `python -m unittest test_map test_batch` to check the pipelines.

## RegistrationFactor-only SLAM

Use `--joint` for a prototype that updates previous poses from scan-to-map matches. It uses only RegistrationFactor and anchors frame zero through its fixed-target constructor. It requires no plane observations, pair list or landmark variables.

1. Align the incoming scan against the current map using the same iterative matcher as odometry. The last optimized pose initializes the search.
2. Rematch at the resulting pose. Group each match by the frame that owns the target point. Keep both points in their local frames and rotate the information matrix into the target frame. Cauchy weighting, if enabled, uses one scale per scan before grouping.
3. Append one factor per target frame. The temporary alignment factors are discarded. Jointly optimize all poses except frame zero with Levenberg–Marquardt. Associations and weights of graph factors stay fixed after insertion.
4. Rebuild the world points, covariances and KD-tree from the original local scans and the updated poses before matching the next scan.

Build with `bash build.sh map`. For an existing cache, run the following from this folder. The prefix selects output files and the count limits the run.

```sh
mkdir -p build/example
OMP_NUM_THREADS=6 build/scan_map build/map07 100 gicp build/example/joint 20 0.001 --cauchy --joint
```

For a fresh comparison using the bundled sample, use an environment with requirements-map.txt and a new output directory.

```sh
OMP_NUM_THREADS=6 ./run-map.sh --joint --cauchy ../data/newer_01 build/example-newer --format newer --neighbors 20 --variance-ratio .001 --voxel .5
RESULTS="$PWD/build/example-newer" ./view.sh --joint
```

The launcher computes baseline.txt in an independent odometry run. joint_online.txt records each pose when first published. joint.txt contains the final revised trajectory. joint_edges.csv gives the target key, source key and match count per factor. The iteration count and convergence flag in joint.csv describe incoming scan alignment. Timing includes graph optimization and map rebuilding. The viewer replays trajectories using the stored scans.

This prototype retains every match and rebuilds the whole index. Even a single match can connect two frames. Nonadjacent edges do not establish a verified loop closure. The graph can become dense, so start with short sequences. Use `python test_map.py` to check both odometry and joint registration.

## Batch registration

Each consecutive frame pair is registered with GICP from identity. RegistrationOptimizer rebuilds RegistrationFactor correspondences before each LM step, both for pairwise odometry and for the joint solve. Frame zero is fixed with NonlinearEquality. There is no distance gate, overlap filter, automatic loop proposal, fitted plane selection, BetweenFactor baseline or hand-tuned robust loss. With no extra observations the graph is a chain. It cannot independently correct accumulated drift.

Run `slam CACHE FRAME_COUNT [LOOP_PAIRS|-] [PLANE_OBSERVATIONS]`. Both optional files use whitespace-separated rows. Give inputs distinct names from the outputs.

- Loop pairs contain `target source` with zero-based nonadjacent frame IDs in increasing order. Each row adds a GICP edge initialized from odometry. Use `-` to omit loops when supplying planes. The caller is responsible for valid associations and sufficient initial overlap.
- Plane rows contain `plane_id frame x y z information`. Coordinates are in the local scan frame. Supply one positive inverse variance per plane, repeated across its observations. SmartGeometryFactor uses mean squared thickness, so the scale is point count times information. Each group needs at least two views and four points to constrain a pose. The local implementation is adapted from gtsam_points d5a114008.
- `odom.txt` contains composed pairwise poses. `registration.txt` contains the joint registration result. `slam.txt` includes any supplied planes and equals registration when none are supplied.

Run from this folder in the original workspace. Set P to the Pixi prefix, D to the gtsam_points_registration source and B to its matching RegistrationFactor-enabled build if relocated. The tested build uses GTSAM RegistrationFactor 56a04e01f. The final preparation arguments are input voxel width (0 keeps all points), covariance neighborhood size and normal/tangential variance ratio. Values below are example model settings.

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
"$ROOT/.pixi/envs/default/bin/python" ../../../evaluate.py "$ROOT/build/kitti/cache" "$ROOT/build/datasets/kitti-odometry/dataset"
PYTHONPATH="$ROOT/build/registration-check/vidlib" ~/.local/share/uv/python/cpython-3.12-linux-x86_64-gnu/bin/python ../../../plot.py)
```

Each run replaces outputs in the current directory. Poses are row-major 3x4 transforms from scan to initial LiDAR frame. Evaluation converts KITTI camera poses to LiDAR and fits a rigid transform without scaling for ATE. Ground truth is used only after tracking. The PLY keeps one point per 0.35 m voxel after a 40 m range cut. Top view places positive x right and positive y up.

### SmartGeometryFactor

Each factor represents one shared geometric feature. Add points in their local frame and identify the pose with its key. Repeated keys accumulate into a single moment matrix. Complete the observations before inserting the factor into the graph.

```cpp
auto plane = gtsam_points::SmartGeometryFactor3D::Plane();
for (const auto& [key, localPoint] : observations) {
  plane->add(localPoint, key);
}
graph.add(plane);
```

The cost is half the scale times the mean squared distance to the best-fitting feature. Use the number of points times the inverse variance as the scale to obtain a weighted sum. The 3D factories are `Plane()`, `Edge()` and `PointClusterFactor()`. The 2D factory is `SmartGeometryFactor2D::Line2D()`.

Run `bash build.sh test-smart` to check both dimensions. Numerical derivative tests use right-composed exponential coordinates and disable positive semidefinite projection to compare the analytical Hessian directly. The default solver projects the Hessian before passing it to GTSAM.

## Iridescence replay

Run `./view.sh` from the slam folder in a desktop or WSLg session. The viewer uses the existing KITTI 07 cache and build/plain/replay results. Override CACHE and RESULTS with absolute paths if needed. Set V to an Iridescence environment with a C++17 compiler, Eigen, GLFW and Iridescence (tested with 1.1.3 in the demo Pixi environment). The estimator can run independently of the viewer. Use `./view.sh --test` for a hidden render check on a working display. It writes overview.png and follow.png to the results folder. Adjust Map px, Scan px and Plane px independently of camera zoom.

The viewer opens on the final frame. Play restarts at frame zero. Scrub the timeline or jump to supplied loop pairs. Follow centers the camera on the sensor. Overview fits the trajectory. The orange, blue and green paths are odometry, registration and registration with planes. Lines are lifted one metre for visibility. Pink arches indicate supplied loops.

The gray-blue map accumulates every fifth scan. Yellow shows the current scan. The map, scan and plane points always use the final combined poses. Trajectory checkboxes only toggle overlays. Plane colors cycle across observations in the most recently completed observation group. They identify local groups, not persistent landmarks. Playback at 1x targets 10 scans per second. It replays the batch solution and does not run online optimization.

## Scan-to-map odometry

The C++ estimator reads point clouds only. It initializes each scan at the previous pose. Each Gauss–Newton iteration matches every source point to its Euclidean nearest neighbor in the full accumulated map using an exact KD-tree search. ICP uses identity information. GICP uses the inverse sum of rotated source and map covariance. All input samples enter the map. Memory grows with the total number of points. Outliers can bias the result and repeated matches may oscillate. A step norm below 1e-4 ends the solve. At the 100-step limit the latest iterate is retained and the CSV records whether the step test passed.

Use a Python environment with requirements-map.txt. Specify the GICP model explicitly with `--neighbors` and `--variance-ratio`. Optional `--voxel` samples each input once for both matching and mapping. The default is zero, which uses all points. Long raw sequences can exceed available RAM. KISS-ICP runs separately as an external benchmark with its own internal filtering. Its trajectory never enters either RegistrationFactor method. KITTI uses the recorded XYZ coordinates without elevation correction. TUM uses all positive depth pixels with a 525 px focal length. The TUM limit counts input frames before excluding timestamps beyond motion capture coverage.

```sh
python -m pip install -r requirements-map.txt
bash build.sh map
python test_map.py
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
model=(--neighbors 20 --variance-ratio 0.001)
./run-map.sh ../build/datasets/kitti-odometry/dataset build/map07 --sequence 07 "${model[@]}" --voxel 1
./run-map.sh ../build/datasets/nuscenes build/scene-0061 --format nuscenes --sequence scene-0061 "${model[@]}" --voxel 1
./run-map.sh ../data/newer_01 build/newer --format newer "${model[@]}" --voxel 0.5
./run-map.sh /path/to/rgbd_dataset_freiburg1_desk build/desk --format tum --limit 150 "${model[@]}" --voxel 0.08
RESULTS="$PWD/build/map07" ./view.sh
python score_map.py build/map07 build/scene-0061 --csv build/metrics.csv
```

To reuse a prepared cache run `build/scan_map build/map07 1101 icp build/map07/icp` or `build/scan_map build/map07 1101 gicp build/map07/gicp 20 0.001`. New caches store the same point set in both slots of the existing dense/source format. Regenerate old caches to remove prior sampling and range cuts. Use fresh result directories to keep earlier runs separate.

Scoring uses the KISS-ICP metrics for rigidly aligned position ATE and relative errors over available 100–800 m segments. Step RMSE is the norm-based translation RMSE of consecutive relative pose errors. The viewer can switch the map poses independently of the trajectory overlays. Its map is an accumulated preview, not the full map used in the solver.

KISS-ICP attribution is included in vendor/KISS-ICP-LICENSE. Dataset files are not included.

Create a self-contained HTML trajectory comparison from completed runs with `python report_map.py build/map03 build/map04 build/map07 build/scene-*/ --output build/report`. Each row selects a sequence. Use the checkboxes and XY/XZ/YZ selector to inspect the tracks. Each estimated trajectory is rigidly aligned to reference positions for display. The relative metrics are computed on the original poses.

### Optional Cauchy loss for scan-to-map

Use `./run-map.sh --cauchy DATASET OUTPUT --neighbors 20 --variance-ratio 0.001 --voxel 1` or append `--cauchy` to either `build/scan_map` command. Use separate output directories for each loss. The default remains ordinary least squares. KISS-ICP and batch registration are unaffected.

The optional mode uses a three-dimensional Cauchy residual model. At each iteration, compute squared residual lengths d² in the ICP or GICP information metric. Estimate s² as the median of d² divided by 5.127676810499494, the squared median radius of a standard 3-D Cauchy distribution. For coincident scans the implementation bounds s² from below at floating-point resolution. Multiply each information matrix by s² / (s² + d²) for the next Gauss–Newton solve. This is an iteratively reweighted step with scale and correspondences held fixed during that step. Re-estimating both after each update does not guarantee descent of a single fixed objective.

All matches remain in the solve and all input samples still enter the map. The residual model assumes a common scale after whitening. A small fitted scale can suppress genuine motion when the initial alignment is poor. Check trajectory error, iterations and the convergence flag together.

### Exact correspondence search and threading

For Euclidean search, a cache exists only while registering one scan against the immutable map. A full query returns two neighbors. If the query has moved by distance h and the original second distance was b, every competitor is now at least b - h away. Reuse the first index only when its current distance is strictly smaller than that bound. Otherwise query again. This leaves correspondences free to change on every iteration. GICP always recomputes the rotated covariance and information.

Odometry and local BA keep disjoint KD-trees for finalized scans or windows. Equal numbers of batches merge like carries in a binary counter. Local BA also builds a separate tree for the current window and releases local scans after optimization except for the shared anchor. All trees share the same two nearest candidates during search. Tree merges can still cause occasional slow frames. Joint registration rebuilds a single tree because every pose except the first can change.

Set `OMP_NUM_THREADS` to control covariance estimation and scan-to-map search threads. Each thread writes to the original source index. Scale estimation and the linear solve use the original point order. For a prepared KITTI 07 cache:

```sh
mkdir -p build/experiment
OMP_NUM_THREADS=6 build/scan_map build/map07 100 gicp build/experiment/gicp 20 0.001 --cauchy
```

Run `bash build.sh map` and `python test_map.py` for end-to-end tests. ICP and GICP both select the Euclidean nearest neighbor. GICP evaluates the selected residual with the inverse combined covariance held fixed during each Gauss–Newton step.
