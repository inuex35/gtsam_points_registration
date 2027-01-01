"""LiDAR and depth-only sequence readers. Poses are kept separate from scan alignment."""

import json

import numpy as np
from pyquaternion import Quaternion


def pose(xyz, wxyz):
    t = Quaternion(wxyz).transformation_matrix
    t[:3, 3] = xyz
    return t


def tum(root, count):
    from PIL import Image

    rows = np.loadtxt(root / "depth.txt", dtype=str)[:count]
    gt = np.loadtxt(root / "groundtruth.txt")
    if not np.all(np.diff(gt[:, 0]) > 0):
        raise ValueError("motion capture timestamps must increase")
    for ts, name in rows:
        # Use the first frame with bracketing motion capture poses.
        j = np.searchsorted(gt[:, 0], float(ts))
        if not 0 < j < len(gt):
            continue
        a, b = gt[j - 1 : j + 1]
        u = (float(ts) - a[0]) / (b[0] - a[0])
        q = Quaternion.slerp(
            Quaternion(np.roll(a[4:], 1)), Quaternion(np.roll(b[4:], 1)), amount=u
        )
        t = pose((1 - u) * a[1:4] + u * b[1:4], q.elements)
        with Image.open(root / name) as img:
            depth = np.array(img) / 5000.0
        y, x = np.nonzero(depth > 0)
        z = depth[y, x]
        yield (
            np.column_stack([(x - 319.5) * z / 525, (y - 239.5) * z / 525, z]),
            t,
        )


def newer(root):
    for i, row in enumerate((root / "graph.txt").read_text().splitlines()):
        v = np.array(row.split()[1:], dtype=float)
        points = np.vstack(
            [
                np.fromfile(root / f"{kind}_{10 * i:06d}.bin", dtype="<f4").reshape(
                    -1, 3
                )
                for kind in ("planes", "edges")
            ]
        )
        yield points.astype(float), pose(v[:3], np.roll(v[3:], 1))


def nuscenes(root, name):
    def table(key):
        return json.loads((root / "v1.0-mini" / (key + ".json")).read_text())

    first = next(s["first_sample_token"] for s in table("scene") if s["name"] == name)
    records = {
        s["token"]: s for s in table("sample_data") if "/LIDAR_TOP/" in s["filename"]
    }
    row = next(
        s for s in records.values() if s["sample_token"] == first and s["is_key_frame"]
    )

    def transforms(key):
        return {s["token"]: pose(s["translation"], s["rotation"]) for s in table(key)}

    extrinsics = transforms("calibrated_sensor")
    positions = transforms("ego_pose")
    while True:
        p = (
            np.fromfile(root / row["filename"], dtype="<f4")
            .reshape(-1, 5)[:, :3]
            .astype(float)
        )
        yield (
            p,
            positions[row["ego_pose_token"]]
            @ extrinsics[row["calibrated_sensor_token"]],
        )
        if not row["next"]:
            break
        row = records[row["next"]]


def kitti(root, seq):
    from kiss_icp.datasets.kitti import KITTIOdometryDataset

    data = KITTIOdometryDataset(str(root), seq)
    if not len(data) or len(data) != len(data.gt_poses):
        raise ValueError("incomplete KITTI sequence")
    for i in range(len(data)):
        points = np.fromfile(data.scan_files[i], dtype="<f4").reshape(-1, 4)[:, :3]
        yield points.astype(float), data.gt_poses[i]
