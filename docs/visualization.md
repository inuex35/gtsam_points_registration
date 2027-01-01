# Iridescence replay

After the [quick start](../README.md#quick-start), run this from `slam/` in a desktop or WSLg session.

```bash
RESULTS="$PWD/build/example-ba" ./view.sh --ba
```

Run `./view.sh` from the slam folder in a desktop or WSLg session. The viewer uses the existing KITTI 07 cache and build/plain/replay results. Override CACHE and RESULTS with absolute paths if needed. Set V to an Iridescence environment with a C++17 compiler, Eigen, GLFW and Iridescence (tested with 1.1.3 in the demo Pixi environment). The estimator can run independently of the viewer. Use `./view.sh --test` for a hidden render check on a working display. It writes overview.png and follow.png to the results folder. Adjust Map px, Scan px and Plane px independently of camera zoom.

The viewer opens on the final frame. Play restarts at frame zero. Scrub the timeline or jump to supplied loop pairs. Follow centers the camera on the sensor. Overview fits the trajectory. The orange, blue and green paths are odometry, registration and registration with planes. Lines are lifted one metre for visibility. Pink arches indicate supplied loops.

The gray-blue map accumulates every fifth scan. Yellow shows the current scan. The map, scan and plane points always use the final combined poses. Trajectory checkboxes only toggle overlays. Plane colors cycle across observations in the most recently completed observation group. They identify local groups, not persistent landmarks. Playback at 1x targets 10 scans per second. It replays the batch solution and does not run online optimization.
