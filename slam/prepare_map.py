"""Make identical scan inputs for the two RegistrationFactor map frontends."""

import argparse
from pathlib import Path

import numpy as np
from kiss_icp.voxelization import voxel_down_sample


def write_scan(folder, i, points, voxel):
    dense = np.asarray(points, dtype=np.float64)
    if voxel:
        dense = voxel_down_sample(dense, voxel)
    sparse = dense
    with (folder / f"{i:06d}.bin").open("wb") as f:
        np.array([len(dense), len(sparse)], dtype="<u4").tofile(f)
        dense.astype("<f8").tofile(f)
        sparse.astype("<f8").tofile(f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dataset", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--sequence", default="07")
    ap.add_argument(
        "--format", choices=["kitti", "nuscenes", "tum", "newer"], default="kitti"
    )
    ap.add_argument("--limit", type=int, default=150, help="TUM depth frame limit")
    ap.add_argument(
        "--kiss", action="store_true", help="also run KISS-ICP as a reference"
    )
    ap.add_argument(
        "--voxel", type=float, default=0.0, help="optional input sampling in metres"
    )
    ap.add_argument("--neighbors", type=int, required=True)
    ap.add_argument("--variance-ratio", type=float, required=True)
    args = ap.parse_args()
    if (
        not np.isfinite(args.voxel)
        or args.voxel < 0
        or args.neighbors < 3
        or not 0 < args.variance_ratio <= 1
    ):
        ap.error("expected voxel >= 0, neighbors >= 3 and variance ratio in (0,1]")
    import sequences

    inputs = {
        "kitti": lambda: sequences.kitti(args.dataset, args.sequence),
        "nuscenes": lambda: sequences.nuscenes(args.dataset, args.sequence),
        "tum": lambda: sequences.tum(args.dataset, args.limit),
        "newer": lambda: sequences.newer(args.dataset),
    }
    voxel = args.voxel
    args.output.mkdir(parents=True, exist_ok=True)
    if args.kiss:
        from kiss_icp.config import load_config
        from kiss_icp.kiss_icp import KissICP

        config = load_config(None)
        if voxel:
            config.mapping.voxel_size = voxel
        baseline = KissICP(config)
    refs, estimates = [], []
    for i, (points, t) in enumerate(inputs[args.format]()):
        write_scan(args.output, i, points, voxel)
        refs.append(t)
        if args.kiss:
            baseline.register_frame(points, np.array([]))
            estimates.append(baseline.last_pose.copy())
    if len(refs) < 2:
        raise ValueError("insufficient frames")

    def save(name, poses):
        np.savetxt(args.output / name, np.array(poses)[:, :3].reshape(-1, 12))

    save("reference.txt", refs)
    (args.output / "model.txt").write_text(f"{args.neighbors} {args.variance_ratio}\n")
    (args.output / "voxel.txt").write_text(str(voxel))
    (args.output / "rate.txt").write_text(
        str({"nuscenes": 20, "tum": 30, "newer": 1, "kitti": 10}[args.format])
    )
    if args.kiss:
        save("kiss.txt", estimates)
    print(args.output, len(refs), voxel)


if __name__ == "__main__":
    main()
