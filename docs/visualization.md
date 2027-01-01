# Iridescence replay

From the repository root, run `pixi run viewer` in a desktop or WSLg session
with OpenGL support. Pixi runs the five-scan demo and builds the viewer
in a separate graphics environment. CMake fetches a pinned Iridescence
revision and its submodules on the first viewer build.

For a hidden rendering check on a working display, use `pixi run viewer --test`.
It writes `overview.png` and `follow.png` in `slam/build/example-ba/`.

To replay an existing run after the viewer has been built, set `RESULTS`
to its absolute path. Use `--joint` for the registration-only graph.

```bash
cd slam
RESULTS="$PWD/build/example-ba" ./view.sh --ba
```

The viewer opens on the final frame. Play restarts at frame zero. Scrub the timeline or jump to supplied loop pairs. Follow centers the camera on the sensor. Overview fits the trajectory. In BA mode the three paths show baseline odometry, online estimates and revised poses. Lines are lifted one metre for visibility. Pink arches indicate supplied loops.

The gray-blue map accumulates every fifth scan. Yellow shows the current scan. The map, scan and plane points always use the final combined poses. Trajectory checkboxes only toggle overlays. Plane colors cycle across observations in the most recently completed observation group. They identify local groups. Playback at 1x targets 10 scans per second. It replays the batch solution and does not run online optimization.
