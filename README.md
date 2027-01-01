# gtsam_points_registration

Track each LiDAR scan against the map, then refine recent poses together
using the lines and planes they share. Both stages run on the CPU.

![KITTI 07 with iSAM2 fixed-lag smoothing. Six scan IDs fill each window as the vehicle turns and the map grows.](slam/docs/kitti07.gif)

*KITTI 07, frames 0–99. Yellow marks the incoming scan, blue and green show
the map, and coral traces the estimated path. [Reading the display](docs/visualization.md#kitti-replay)*

## How it works

1. **Tracking.** [RegistrationFactor](slam/scan_map.cpp) aligns each new scan to the map with GICP. Each Gauss–Newton step refreshes the point matches.
2. **Local bundle adjustment.** [SmartGeometryFactor](slam/lidar_ba.cpp) fits shared planes and lines. An iSAM2 fixed-lag smoother refines up to six poses in this example.

Consecutive windows share one scan. The smoother marginalizes older poses
while the map keeps their points. There is no global loop closure.

## Quick start

Install [Pixi](https://pixi.sh/) on Linux x86-64 or WSL2. The SLAM examples
require a GTSAM package that provides both `RegistrationFactor` and
`SmartGeometryFactor`. The current conda-forge GTSAM 4.3.0 build lacks both.

```bash
git clone --branch feature/lidar-slam https://github.com/inuex35/gtsam_points_registration.git
cd gtsam_points_registration
pixi run demo
```

The demo runs [odometry and local BA](slam/README.md) on five bundled Newer College scans.
Scores appear in `slam/build/example-ba/metrics.csv`. The KITTI replay above uses a separate dataset.

| Command | Purpose |
| --- | --- |
| `pixi run build` | Build the CPU scan-to-map executable |
| `pixi run test` | Check geometry derivatives, GICP and local BA |
| `pixi run viewer` | Run the demo and open [Iridescence](docs/visualization.md) |

[Build with CMake](docs/registration.md#build-with-cmake)

## Performance

Local BA averaged **49.6 ms per scan** with **5.64 cm position ATE** on KITTI 07
(frames 0–99, one run, six CPU threads, archived input). Five scans took over 100 ms.

[Benchmarks](docs/benchmarks.md) · [Datasets](docs/datasets.md) · [Algorithm](docs/algorithm.md) · [C++ API](docs/registration.md#registrationoptimizer)

## License and data

The animation derives from [KITTI 07](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)
by Andreas Geiger, Philip Lenz and Raquel Urtasun and is shared under [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/).

See the original [MIT license](LICENSE) and the [test data notice](data/IMPORTANT_NOTES).
The bundled KITTI and Newer College data are for noncommercial use only
(CC BY-NC-SA 3.0 and 4.0 respectively).

This independent repository is based on
[koide3/gtsam_points](https://github.com/koide3/gtsam_points) and the
[standard optimizer changes](https://github.com/inuex35/gtsam_points/tree/e32e31a99abc1a341f72d7336bfc5587d4cd364b).
