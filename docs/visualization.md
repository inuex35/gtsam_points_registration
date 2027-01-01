# LiDAR SLAM visualization

## Iridescence replay

From the repository root, run `pixi run viewer` in a desktop or WSLg session
with OpenGL support. Pixi runs the five-scan demo and builds the viewer
in a separate graphics environment. CMake fetches a pinned Iridescence
revision and its submodules on the first viewer build.

For a hidden rendering check on a working display, use `pixi run viewer --test`.
It writes `overview.png` and `follow.png` in `slam/build/example-ba/`.

To replay an existing run after the viewer has been built, set `RESULTS`
to its absolute path. Omit `--ba` to view GICP odometry alone.

```bash
cd slam
RESULTS="$PWD/build/example-ba" ./view.sh --ba
```

The viewer starts at the final frame. Play restarts from frame zero.
Follow centers the camera on the sensor. Overview fits the trajectory.
The preview map accumulates every fifth scan. Yellow marks the current scan.

In BA mode, the three paths show independent GICP odometry, online poses
and revised poses. Select **Map poses** to change which trajectory places
the points. The trajectory checkboxes only toggle the path overlays.

## KITTI replay

The [README animation](../slam/docs/kitti07.gif) replays 100 scans at 10 Hz
with a pause at the end. It uses the [benchmark clip](benchmarks.md) and
the estimated poses. Ground truth only enters the accuracy calculation.

- **BA window** fills as scans arrive. The first frame anchors the window.
  Frame 005 closes the first window and anchors the next. The last window
  contains frames 095–099, so one slot stays empty.
- **Last BA update** shows the most recently completed window. Planes and
  lines count the geometric factors used for that solve.
- **Max shift** is the largest change in a previously reported sensor
  position in that window, in millimetres. It compares the online and
  revised trajectories. ATE separately measures accuracy against ground truth.

The renderer places each scan at its online pose until its window closes,
then redraws it at its revised pose. The position corrections are shown
at true scale. This view uses a fixed projection for KITTI 07.

### Regenerate the GIF

Use the first 100 frames of a [prepared KITTI 07 cache](datasets.md).
From the repository root, run `pixi run build`, then `pixi shell`.
The renderer needs the DejaVu Sans and DejaVu Sans Mono fonts.

```bash
cd slam
mkdir -p build/replay
OMP_NUM_THREADS=6 build/scan_map build/map07 100 build/replay/ba 20 0.001 --cauchy --ba 6 2 0.05
python tools/kitti_replay.py build/map07 build/replay docs/kitti07.gif
```

The archived benchmark cache used separate map and source samples.
Fresh caches can produce different geometry counts and pose corrections.
See the [KITTI attribution and license](../README.md#license-and-data).
