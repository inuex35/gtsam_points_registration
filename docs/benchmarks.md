# LiDAR SLAM benchmarks

## KITTI 07, frames 0–99

Each row is one run over the same 54.4 m clip with six CPU threads. Both
versions use incremental KD-tree indexing. Times include reading prepared
scans, alignment, optimization and map updates. Cache preparation and
visualization are excluded. ATE measures the RMS position error after
rigid alignment to the reference trajectory.

| Backend | Mean ms/scan | Position ATE (cm) | Peak MiB |
| --- | ---: | ---: | ---: |
| Local BA, LM | 52.3 | 5.97 | 133 |
| Local BA, iSAM2 fixed lag | 49.6 | 5.64 | 140 |
| Registration only, LM | 177.5 | 5.91 | 291 |
| Registration only, iSAM2 | 165.8 | 5.93 | 281 |

The fixed-lag run processed 20 windows with at most six active poses.
Five frames took longer than 100 ms and the slowest took 260 ms. The
smoother bounds the number of poses in the solve. Map memory still grows
with distance. This short clip cannot establish long-distance drift.

The archived cache uses a denser map cloud than the source cloud. Current
cache preparation uses identical samples for both. To time the solver on
your own [KITTI cache](datasets.md), run from the `slam/` directory.

```bash
mkdir -p build/benchmark
export OMP_NUM_THREADS=6 OPENBLAS_NUM_THREADS=1
/usr/bin/time -v build/scan_map build/map07 100 gicp build/benchmark/ba 20 0.001 --cauchy --ba 6 2 0.05
/usr/bin/time -v build/scan_map build/map07 100 gicp build/benchmark/joint 20 0.001 --cauchy --joint
```

## Historical comparison before incremental indexing and iSAM2

Position ATE in centimetres, measured as RMS position error after rigid
alignment without scale correction. Lower is better.

| Sequence | Frames | GICP odometry | Registration only | Local BA |
| --- | ---: | ---: | ---: | ---: |
| KITTI 07, 0–99 | 100 | 6.06 | **5.91** | 5.97 |
| KITTI 07, 1050–1100 | 51 | 4.09 | 3.92 | **3.77** |
| nuScenes mini, scene-0553 | 50 | 0.28 | **0.25** | 0.29 |
| TUM RGB-D, freiburg2_xyz | 50 | 1.15 | 1.22 | **0.88** |
| Newer College, bundled feature clouds | 5 | **1.19** | 1.21 | 1.32 |

These measurements predate incremental indexing. Local BA improved on the registration-only graph in two of five runs.
For the first 100 KITTI frames it used 203 MiB peak memory versus 297 MiB
for the registration-only graph. Single-run times were 16.92 s and 18.03 s,
respectively. These short clips test different conditions. In particular,
the nuScenes excerpt is nearly stationary and the KITTI tail starts with
an empty map.

[Download the measurements](../slam/docs/short-runs.csv) · ATE is in metres in the
CSV. All methods used the same archived inputs with Cauchy weighting, 20
neighbors, a 0.001 variance ratio and six search threads. BA used six scans
per window, 2 m cells and 0.05 m noise standard deviation. TUM used 0.25 m
cells and 0.01 m noise. The original cache used separate dense and source
sampling. Fresh caches use the same samples for both, so the quick start
will give different numbers.
