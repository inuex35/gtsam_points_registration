# LiDAR SLAM

Start with the [five-scan example](../README.md#quick-start). Run the commands in the guides from this directory unless indicated otherwise.

| Mode | What can move after a scan arrives? |
| --- | --- |
| GICP odometry | Only the incoming pose. Earlier map points stay fixed. |
| [Local LiDAR BA](../docs/algorithm.md#scan-to-map-frontend-and-local-lidar-bundle-adjustment) · `--ba` | Poses inside the current window. Shared lines and planes constrain relative motion. |

Run `./run-map.sh` for GICP alone. Add `--ba 6 2 0.05` to run GICP and local BA separately. Compare `baseline`
with `ba` for final trajectory accuracy. Compare `ba_online` with `ba` to
see how later scans changed earlier estimates. The five scans form one
partial window. The reference poses come from the bundled graph.

## Guides

- [Algorithm and solver updates](../docs/algorithm.md)
- [Dataset preparation and evaluation](../docs/datasets.md)
- [Results and timing](../docs/benchmarks.md)
- [Iridescence replay](../docs/visualization.md)
- [Build options and C++ API](../docs/registration.md)

From the repository root, run `pixi run test` to check both modes.
