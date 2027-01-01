# LiDAR SLAM algorithm

The frontend uses Gauss–Newton with fresh correspondences on each iteration. The two online backends each call iSAM2 once per update. Local BA updates at window boundaries. Joint registration updates on every incoming scan after initialization.

Run these examples from `slam/` after [preparing a cache](datasets.md).

## Scan-to-map odometry

The C++ estimator reads point clouds only. It initializes each scan at the previous pose. Each Gauss–Newton iteration matches every source point to its Euclidean nearest neighbor in the full accumulated map using an exact KD-tree search. ICP uses identity information. GICP uses the inverse sum of rotated source and map covariance. All input samples enter the map. Memory grows with the total number of points. Outliers can bias the result and repeated matches may oscillate. A step norm below 1e-4 ends the solve. At the 100-step limit the latest iterate is retained and the CSV records whether the step test passed.

## Scan-to-map frontend and local LiDAR bundle adjustment

The three BA arguments are the number of scans per window (at least two), spatial cell width in metres and assumed isotropic point noise standard deviation in metres. Use a fresh result directory. The launcher runs an independent GICP baseline for comparison. To run only the new pipeline on an existing cache:

```sh
mkdir -p build/short-ba
OMP_NUM_THREADS=6 build/scan_map build/map07 100 gicp build/short-ba/ba 20 0.001 --cauchy --ba 6 2.0 0.05
```

1. RegistrationFactor aligns the current scan to the accumulated map. The estimated poses initialize the backend. No registration edges, motion measurements or external plane labels are added to the BA graph.
2. Collect the window's dense points in the first scan frame. Points sharing a cubic cell are provisionally associated. Each cell is modeled by one Gaussian with known isotropic noise and zero to three free principal variances above the noise floor. Select the dimension d by minimum BIC, using 3d - d(d-1)/2 covariance parameters. The common mean cancels. This assumes one feature per cell and independent noise. Cell boundaries can split a surface, and unrelated returns can share a cell.
3. Retain multi-view lines and planes with more than d+1 observations. Add one SmartGeometryFactor per group using local coordinates and scale N / sigma². Associations stay fixed during this solve. Cauchy weighting applies only to the frontend.
4. Test local observability by eliminating each feature's offset and orientation from its point residual Jacobian and checking the rank of the pose information matrix with the first pose held fixed. A deficient window retains the frontend poses and ends the connected segment. Full numerical rank does not guarantee good conditioning or correct associations.
5. Update the iSAM2-based IncrementalFixedLagSmoother once per completed window. Use frame indices as timestamps and a lag of window size minus one. A single pose prior defines the coordinate system at the start of each connected segment. Reuse the boundary key and add only new poses. Express the solution relative to the boundary pose so previously sealed map points stay fixed. Windows share one boundary frame. The final partial window runs if it contains at least two scans. Update world points and covariances only for the revised window. The shared anchor already belongs to the previous window. The map retains every point. This prototype performs local BA without global loop correction.

For `--ba 6 2.0 0.05` the first three updates cover frames 0–5, 5–10 and 10–15. The lag is five frame intervals. The smoother marginalizes older keys on update. The archived trajectory and map keep the finalized estimates.

The launcher writes `baseline.txt`, `ba_online.txt` (each pose when first emitted), `ba.txt` (revised trajectory), and `ba_windows.csv` (factor counts, rank, optimization status, costs and active pose count). In `ba.csv`, convergence refers to scan alignment, and frame time includes the map update and any BA solve. Run `python -m unittest test_map test_batch` to check the pipelines.

### SmartGeometryFactor

Each factor represents one shared geometric feature. Add points in their local frame and identify the pose with its key. Repeated keys accumulate into a single moment matrix. Complete the observations before inserting the factor into the graph.

```cpp
auto plane = gtsam::SmartGeometryFactor<gtsam::Pose3>::Plane();
for (const auto& [key, localPoint] : observations) {
  plane->add(localPoint, key);
}
graph.add(plane);
```

The cost is half the scale times the mean squared distance to the best-fitting feature. Use the number of points times the inverse variance as the scale to obtain a weighted sum. The 3D factories are `Plane()`, `Edge()` and `PointClusterFactor()`. The 2D factory is `gtsam::SmartGeometryFactor<gtsam::Pose2>::Line2D()`.

Run `pixi run test` from the repository root to check both dimensions. Numerical derivative tests use right-composed exponential coordinates and disable positive semidefinite projection to compare the analytical Hessian directly. The default solver projects the Hessian before passing it to GTSAM.

## RegistrationFactor-only SLAM

Use `--joint` for a prototype that updates previous poses from scan-to-map matches. It uses only RegistrationFactor and anchors frame zero through its fixed-target constructor. It requires no plane observations, pair list or landmark variables.

1. Align the incoming scan against the current map using the same iterative matcher as odometry. The last optimized pose initializes the search.
2. Rematch at the resulting pose. Group each match by the frame that owns the target point. Keep both points in their local frames and rotate the information matrix into the target frame. Cauchy weighting, if enabled, uses one scale per scan before grouping.
3. Append one factor per target frame. The temporary alignment factors are discarded. Pass only the incoming pose and its new factors to a persistent iSAM2 solver. All poses except frame zero can change. Associations and weights of graph factors stay fixed after insertion.
4. Rebuild the world points, covariances and KD-tree from the original local scans and the updated poses before matching the next scan.

For an existing cache, run the following from this folder. The prefix selects output files and the count limits the run.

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

Run `pixi run test` from the repository root for end-to-end tests. ICP and GICP both select the Euclidean nearest neighbor. GICP evaluates the selected residual with the inverse combined covariance held fixed during each Gauss–Newton step.
