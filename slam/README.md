# LiDAR SLAM

Start with the [five-scan example](../README.md#quick-start). Run the commands in the guides from this directory unless indicated otherwise.

| Mode | What can move after a scan arrives? |
| --- | --- |
| Odometry | Only the incoming pose. Earlier map points stay fixed. |
| [Registration only](../docs/algorithm.md#registrationfactor-only-slam) · `--joint` | All poses except frame zero. Point pairs connect scans to the frames that supplied their matches. |
| [Local LiDAR BA](../docs/algorithm.md#scan-to-map-frontend-and-local-lidar-bundle-adjustment) · `--ba` | Poses inside the current window. Shared lines and planes constrain relative motion. |

The script runs GICP odometry and local BA separately. Compare `baseline`
with `ba` for final trajectory accuracy. Compare `ba_online` with `ba` to
see how later scans changed earlier estimates. The five scans form one
partial window. The reference poses come from the bundled graph.

## Guides

- [Algorithm and solver updates](../docs/algorithm.md)
- [Dataset preparation and evaluation](../docs/datasets.md)
- [Results and timing](../docs/benchmarks.md)
- [Iridescence replay](../docs/visualization.md)
- [Build options, C++ API and offline registration](../docs/registration.md)

Run `python test_map.py` after `bash build.sh map` to check all three modes.
