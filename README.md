# gtsam_points_registration

CPU point cloud registration and LiDAR SLAM with GTSAM.

![A LiDAR scan turns a corner on KITTI 07. The local map grows and the bars track pose revisions after each bundle adjustment.](slam/docs/kitti07.gif)

*KITTI 07, frames 0–99, recorded with the earlier LM backend. Yellow shows the current scan, blue and green the map,
and coral the trajectory. Bars show the largest position revision per window (mm).*

## How it works

- **Tracking** uses [RegistrationFactor](slam/scan_map.cpp) to align each scan to the map with GICP.
- **Local LiDAR BA** uses [SmartGeometryFactor](slam/lidar_ba.cpp) and iSAM2 fixed-lag smoothing to refine recent poses from shared planes and lines.

The map retains all points. The local backend does not perform global loop closure.

## Installation

Use C++17 with OpenMP, CMake 3.22+, Eigen, Boost, TBB and GTSAM 4.3.
Set `P` to your dependency prefix if it differs from `.pixi/envs/default`.
See [build options](docs/registration.md) if GTSAM already includes RegistrationFactor.

```bash
git clone --branch feature/lidar-slam https://github.com/inuex35/gtsam_points_registration.git
cd gtsam_points_registration
git clone --single-branch --branch feature/registration-factor \
  https://github.com/inuex35/gtsam.git build/registration-source
git -C build/registration-source checkout f83ee28ecfa326cd4af85a4bb34fa4febd7c797f
cmake -S . -B build/cpu -DCMAKE_BUILD_TYPE=Release \
  -DGTSAM_POINTS_REGISTRATION_SOURCE="$PWD/build/registration-source"
cmake --build build/cpu --parallel 4 --target gtsam_points
```

## Quick start

Run local BA on the five bundled Newer College scans in a Python environment.

```bash
cd slam
python -m pip install -r requirements-map.txt
bash build.sh map
OMP_NUM_THREADS=6 ./run-map.sh --ba 6 2.0 0.05 --cauchy \
  ../data/newer_01 build/example-ba --format newer \
  --neighbors 20 --variance-ratio 0.001 --voxel 0.5
cat build/example-ba/metrics.csv
```

Compare `baseline` (GICP alone) and `ba` (revised poses) in the output.
See the [SLAM guide](slam/README.md) for other modes and [Iridescence replay](docs/visualization.md).

## Performance

Local BA averaged **49.6 ms per scan** with **5.64 cm position ATE** on KITTI 07
(frames 0–99, one run, six CPU threads, archived input). Five scans took over 100 ms.

[Benchmarks](docs/benchmarks.md) · [Datasets](docs/datasets.md) · [Algorithm](docs/algorithm.md) · [C++ API](docs/registration.md#batch-registration)

## License and data

The animation derives from [KITTI 07](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)
by Andreas Geiger, Philip Lenz and Raquel Urtasun and is shared under [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/).

See the original [MIT license](LICENSE) and the [test data notice](data/IMPORTANT_NOTES).
The bundled KITTI and Newer College data are for noncommercial use only
(CC BY-NC-SA 3.0 and 4.0 respectively).

This independent repository is based on
[koide3/gtsam_points](https://github.com/koide3/gtsam_points) and the
[standard optimizer changes](https://github.com/inuex35/gtsam_points/tree/e32e31a99abc1a341f72d7336bfc5587d4cd364b).
