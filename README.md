# gtsam_points_registration

CPU point cloud registration and LiDAR SLAM with GTSAM.

![A LiDAR scan turns a corner on KITTI 07. The local map grows and the bars track pose revisions after each bundle adjustment.](slam/docs/kitti07.gif)

*KITTI 07, frames 0–99, recorded with the earlier LM backend. Yellow shows the current scan, blue and green the map,
and coral the trajectory. Bars show the largest position revision per window (mm).*

## How it works

- **Tracking** uses [RegistrationFactor](slam/scan_map.cpp) to align each scan to the map with GICP.
- **Local LiDAR BA** uses [SmartGeometryFactor](slam/lidar_ba.cpp) and iSAM2 fixed-lag smoothing to refine recent poses from shared planes and lines.

The map retains all points. The local backend does not perform global loop closure.

## Quick start

Install [Pixi](https://pixi.sh/) on Linux x86-64 or WSL2. The SLAM examples
require a GTSAM package that provides both `RegistrationFactor` and
`SmartGeometryFactor`. The current conda-forge GTSAM 4.3.0 build lacks both.

```bash
git clone --branch feature/lidar-slam https://github.com/inuex35/gtsam_points_registration.git
cd gtsam_points_registration
pixi run demo
```

The demo builds the CPU pipeline, processes five bundled Newer College scans
and writes [odometry and local BA](slam/README.md) scores to
`slam/build/example-ba/metrics.csv`.

| Command | Purpose |
| --- | --- |
| `pixi run build` | Build all CPU SLAM examples |
| `pixi run test` | Check geometry derivatives and both SLAM pipelines |
| `pixi run viewer` | Run the demo and open [Iridescence](docs/visualization.md) |

[Build with CMake](docs/registration.md#build-with-cmake)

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
