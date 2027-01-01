# Datasets and evaluation

Run these examples from `slam/` after [installation](../README.md#installation). Supply the paths to your local datasets.

Use a Python environment with requirements-map.txt. Specify the GICP model explicitly with `--neighbors` and `--variance-ratio`. Optional `--voxel` samples each input once for both matching and mapping. The default is zero, which uses all points. Long raw sequences can exceed available RAM. KISS-ICP runs separately as an external benchmark with its own internal filtering. Its trajectory never enters either RegistrationFactor method. KITTI uses the recorded XYZ coordinates without elevation correction. TUM uses all positive depth pixels with a 525 px focal length. The TUM limit counts input frames before excluding timestamps beyond motion capture coverage.

```sh
python -m pip install -r requirements-map.txt
bash build.sh map
python test_map.py
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
model=(--neighbors 20 --variance-ratio 0.001)
./run-map.sh ../build/datasets/kitti-odometry/dataset build/map07 --sequence 07 "${model[@]}" --voxel 1
./run-map.sh ../build/datasets/nuscenes build/scene-0061 --format nuscenes --sequence scene-0061 "${model[@]}" --voxel 1
./run-map.sh ../data/newer_01 build/newer --format newer "${model[@]}" --voxel 0.5
./run-map.sh /path/to/rgbd_dataset_freiburg1_desk build/desk --format tum --limit 150 "${model[@]}" --voxel 0.08
RESULTS="$PWD/build/map07" ./view.sh
python score_map.py build/map07 build/scene-0061 --csv build/metrics.csv
```

To reuse a prepared cache run `build/scan_map build/map07 1101 icp build/map07/icp` or `build/scan_map build/map07 1101 gicp build/map07/gicp 20 0.001`. New caches store the same point set in both slots of the existing dense/source format. Regenerate old caches to remove prior sampling and range cuts. Use fresh result directories to keep earlier runs separate.

Scoring uses the KISS-ICP metrics for rigidly aligned position ATE and relative errors over available 100–800 m segments. Step RMSE is the norm-based translation RMSE of consecutive relative pose errors. The viewer can switch the map poses independently of the trajectory overlays. Its map is an accumulated preview, not the full map used in the solver.

KISS-ICP attribution is included in [the vendor license](../slam/vendor/KISS-ICP-LICENSE). Only the small sample datasets are bundled.

Create a self-contained HTML trajectory comparison from completed runs with `python report_map.py build/map03 build/map04 build/map07 build/scene-*/ --output build/report`. Each row selects a sequence. Use the checkboxes and XY/XZ/YZ selector to inspect the tracks. Each estimated trajectory is rigidly aligned to reference positions for display. The relative metrics are computed on the original poses.
