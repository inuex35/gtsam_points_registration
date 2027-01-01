# LiDAR SLAM benchmarks

## KITTI 07, frames 0–99

The [KITTI replay](visualization.md#kitti-replay) covers 54.4 m. On the same
archived input, GICP alone reached **6.06 cm** position ATE and fixed-lag
BA reached **5.64 cm**. ATE measures the RMS position error after rigid
alignment to the reference trajectory. This short clip cannot establish
long-distance drift.

The original six-thread BA run took 4.96 s for 100 scans and peaked at
140 MiB. Five frames took over 100 ms. The slowest took 260 ms. The GIF
run reproduced the trajectory and all 20 window updates in 7.39 s.
Both runs used local development versions of the two GTSAM factors.
Times include reading prepared scans, alignment, optimization and map
updates. Cache preparation and visualization are excluded.

The archived cache uses a denser map cloud than the source cloud. Current
cache preparation uses identical samples for both. To time the solver on
your own [KITTI cache](datasets.md), run from the `slam/` directory.

```bash
mkdir -p build/benchmark
export OMP_NUM_THREADS=6 OPENBLAS_NUM_THREADS=1
/usr/bin/time -v build/scan_map build/map07 100 build/benchmark/ba 20 0.001 --cauchy --ba 6 2 0.05
/usr/bin/time -v build/scan_map build/map07 100 build/benchmark/baseline 20 0.001 --cauchy
```

The [historical measurements](../slam/docs/short-runs.csv) predate
incremental indexing and iSAM2. They include retired experimental modes.
