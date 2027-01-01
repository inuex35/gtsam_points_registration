"""Score unscaled SE(3) trajectories and report odometry metrics."""

import argparse
import csv
from pathlib import Path

import numpy as np
from kiss_icp.metrics import absolute_trajectory_error, sequence_error


def read(path):
    a = np.loadtxt(path, ndmin=2)
    if a.shape[1] != 12 or len(a) < 2 or not np.isfinite(a).all():
        raise ValueError(path)
    out = np.tile(np.eye(4), (len(a), 1, 1))
    out[:, :3] = a.reshape(-1, 3, 4)
    r = out[:, :3, :3]
    if not np.allclose(r.transpose(0, 2, 1) @ r, np.eye(3), atol=1e-5) or np.any(
        np.linalg.det(r) < 0
    ):
        raise ValueError(f"Invalid rotation in {path}")
    return out


def delta(x):
    return np.linalg.inv(x[:-1]) @ x[1:]


def score(folder, names=None):
    if names is None:
        # A reused folder may still contain BA files from an earlier run.
        metrics = folder / "metrics.csv"
        if metrics.exists():
            with metrics.open() as stream:
                has_ba = any(row["method"] == "ba" for row in csv.DictReader(stream))
        else:
            has_ba = (folder / "ba.txt").exists()
        names = ["baseline", "ba_online", "ba"] if has_ba else ["baseline"]
    gt = read(folder / "reference.txt")
    length = np.linalg.norm(np.diff(gt[:, :3, 3], axis=0), axis=1).sum()
    for name in names:
        est = read(folder / (name + ".txt"))
        if len(est) != len(gt):
            raise ValueError(f"{name}: {len(est)} of {len(gt)} frames")
        ate = absolute_trajectory_error(gt, est)[1]
        t, r = sequence_error(gt, est) if length > 100 else (None, None)
        err = np.linalg.inv(delta(gt)) @ delta(est)
        rms = np.sqrt(np.mean(np.sum(err[:, :3, 3] ** 2, axis=1)))
        capped = None
        trace = folder / (name + ".csv")
        if name in ("baseline", "ba") and trace.exists():
            with trace.open() as f:
                iterations = list(csv.DictReader(f))
            if [int(x["frame"]) for x in iterations] != list(range(len(gt))):
                raise ValueError(f"Trace does not match poses in {trace}")
            capped = sum(int(x["steps"]) >= 100 for x in iterations)
        yield {
            "sequence": folder.name,
            "method": name,
            "frames": len(gt),
            "length_m": length,
            "ate_m": ate,
            "translation_pct": t,
            "rotation_deg_100m": None if r is None else 100 * r,
            "step_rmse_cm": 100 * rms,
            "frames_at_cap": capped,
        }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folders", type=Path, nargs="+")
    p.add_argument("--methods", nargs="+")
    p.add_argument("--csv", type=Path)
    args = p.parse_args()
    rows = [r for folder in args.folders for r in score(folder, args.methods)]
    for row in rows:
        print(
            " ".join(
                f"{k}={v:.4f}" if isinstance(v, float) else f"{k}={v}"
                for k, v in row.items()
                if v is not None
            )
        )
    if args.csv:
        with args.csv.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
