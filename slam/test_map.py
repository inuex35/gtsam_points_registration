"""Exercise map registration on asymmetric 3-D scans and a known trajectory."""

import csv
import os
import subprocess
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from pyquaternion import Quaternion

from prepare_map import write_scan
from score_map import read


class RegistrationTest(unittest.TestCase):
    def test_unfiltered_map(self):
        # Distant returns and repeated observations must all enter the map.
        rng = np.random.default_rng(6)
        points = rng.uniform(-2, 2, (700, 3))
        points[0, 0] = 120
        with TemporaryDirectory() as d:
            path = Path(d)
            for i in range(20):
                write_scan(path, i, points + rng.normal(0, 0.04, points.shape), 0)
            exe = Path(__file__).parent.resolve() / "build/scan_map"
            subprocess.run(
                [str(exe), d, "20", "gicp", str(path / "gicp"), "20", "0.001"],
                check=True,
            )
            with (path / "gicp.csv").open() as f:
                rows = list(csv.DictReader(f))[1:]

            self.assertEqual(len(rows), 19)
            for i, r in enumerate(rows, start=1):
                self.assertEqual(int(r["map_points"]), (i + 1) * len(points))
                self.assertEqual(int(r["hits"]), len(points))
                self.assertEqual(
                    bool(int(r["converged"])), float(r["final_step"]) < 1e-4
                )
                if not int(r["converged"]):
                    self.assertEqual(int(r["steps"]), 100)

    def test_cauchy(self):
        rng = np.random.default_rng(17)
        target = rng.uniform(-4, 4, (600, 3))
        motion = np.array([0.04, -0.02, 0.01])
        source = target - motion + rng.normal(0, 0.002, target.shape)
        source[:60, 0] += 12
        exe = Path(__file__).parent.resolve() / "build/scan_map"
        with TemporaryDirectory() as d:
            path = Path(d)
            write_scan(path, 0, target, 0)
            for method in ["icp", "gicp"]:
                with self.subTest(method=method):
                    cmd = [str(exe), d, "2", method, str(path / method)]
                    if method == "gicp":
                        cmd.extend(["20", "0.001"])
                    write_scan(path, 1, source, 0)
                    subprocess.run(cmd, check=True)
                    raw = read(path / (method + ".txt"))[1, :3, 3]
                    subprocess.run([*cmd, "--cauchy"], check=True)
                    robust = read(path / (method + ".txt"))[1, :3, 3]
                    self.assertLess(
                        np.linalg.norm(robust - motion), np.linalg.norm(raw - motion)
                    )
                    np.testing.assert_allclose(robust, motion, atol=0.002)
                    with (path / (method + ".csv")).open() as f:
                        self.assertEqual(
                            int(list(csv.DictReader(f))[1]["hits"]), len(source)
                        )
                    # Zero median, including a scan with only exact matches.
                    write_scan(path, 1, target, 0)
                    subprocess.run([*cmd, "--cauchy"], check=True)
                    np.testing.assert_allclose(
                        read(path / (method + ".txt"))[1], np.eye(4), atol=1e-12
                    )

    def test_search_threads(self):
        rng = np.random.default_rng(22)
        target = rng.normal(size=(200, 3))
        exe = Path(__file__).parent.resolve() / "build/scan_map"
        with TemporaryDirectory() as d:
            path = Path(d)
            for i in range(4):
                write_scan(path, i, target - [0.01 * i, 0, 0], 0)
            for options in [[], ["--cauchy"]]:
                with self.subTest(options=options):
                    for threads in ["1", "3"]:
                        subprocess.run(
                            [
                                exe,
                                d,
                                "4",
                                "gicp",
                                path / threads,
                                "20",
                                ".001",
                                *options,
                            ],
                            env=dict(os.environ, OMP_NUM_THREADS=threads),
                            check=True,
                        )
                    self.assertEqual(
                        (path / "1.txt").read_bytes(), (path / "3.txt").read_bytes()
                    )
                    np.testing.assert_allclose(
                        read(path / "3.txt")[-1, :3, 3], [0.03, 0, 0], atol=1e-5
                    )
            invalid = subprocess.run(
                [exe, d, "4", "icp", path / "invalid", "--unknown"],
                capture_output=True,
                check=False,
            )
            self.assertNotEqual(invalid.returncode, 0)

    def test_geometry_backend(self):
        rng = np.random.default_rng(9)
        # Three orthogonal planes and a line in distinct spatial cells.
        patches = []
        for axis in range(3):
            points = rng.uniform(0.15, 0.85, size=(120, 3))
            points[:, axis] = 0.5
            points[:, 0] += 2 * axis
            patches.append(points)
        line = np.full((60, 3), 0.5)
        line[:, 0] = np.linspace(6.15, 6.85, len(line))
        patches.append(line)
        exe = Path(__file__).parent.resolve() / "build/scan_map"
        with TemporaryDirectory() as d:
            path = Path(d)
            cmd = [exe, d, "12", "icp", path / "ba", "--ba", "4", "1", "0.01"]
            for case in ["full", "planar", "empty"]:
                with self.subTest(case=case):
                    target = np.vstack(patches) if case == "full" else patches[0]
                    if case == "empty":
                        target = np.indices((4, 4, 4)).reshape(3, -1).T * 2.0 + 0.5
                    for i in range(12):
                        scan = target - [0.01 * i, 0, 0]
                        if case == "full":
                            scan += rng.normal(0, 0.002, scan.shape)
                        write_scan(path, i, scan, 0)
                    subprocess.run(cmd, check=True)
                    with (path / "ba_windows.csv").open() as f:
                        windows = list(csv.DictReader(f))
                    self.assertEqual(
                        [(r["first"], r["last"]) for r in windows],
                        [("0", "3"), ("3", "6"), ("6", "9"), ("9", "11")],
                    )
                    final = read(path / "ba.txt")
                    online = read(path / "ba_online.txt")
                    np.testing.assert_array_equal(final[0], np.eye(4))
                    np.testing.assert_allclose(
                        final[:, 0, 3], np.arange(12) * 0.01, atol=0.005
                    )
                    np.testing.assert_array_equal(final[3:10:3], online[3:10:3])
                    for r in windows:
                        if case == "full":
                            self.assertEqual((r["lines"], r["planes"]), ("1", "3"))
                            self.assertEqual(r["optimized"], "1")
                            self.assertEqual(int(r["active_poses"]), 4)
                            self.assertLess(
                                float(r["cost_after"]), float(r["cost_before"])
                            )
                            self.assertGreater(np.linalg.norm(final - online), 1e-7)
                        else:
                            self.assertEqual(r["optimized"], "0")
                            self.assertEqual(int(r["active_poses"]), 0)
                            self.assertLess(int(r["rank"]), int(r["dof"]))
                            np.testing.assert_array_equal(final, online)
            bad = subprocess.run([*cmd, "--joint"], capture_output=True, check=False)
            self.assertNotEqual(bad.returncode, 0)

    def test_window_index_matches_single_tree(self):
        # Tiny cells isolate all samples, so BA leaves the poses untouched.
        # Compare several tree merges and a partial window to a single tree.
        rng = np.random.default_rng(51)
        target = rng.uniform(-3, 3, (320, 3))
        exe = Path(__file__).parent.resolve() / "build/scan_map"
        with TemporaryDirectory() as d:
            path = Path(d)
            counts = []
            for i in range(27):
                subset = target[rng.random(len(target)) < 0.8]
                scan = subset - [0.02 * i, 0, 0] + rng.normal(0, 0.005, subset.shape)
                write_scan(path, i, scan, 0)
                counts.append(len(scan))
            for window in ("4", "27"):
                subprocess.run(
                    [exe, d, "27", "gicp", path / window, "20", "0.001",
                     "--cauchy", "--ba", window, "0.0001", "0.01"],
                    check=True,
                )
                with (path / f"{window}.csv").open() as f:
                    sizes = [int(r["map_points"]) for r in csv.DictReader(f)]
                np.testing.assert_array_equal(sizes, np.cumsum(counts))
                with (path / f"{window}_windows.csv").open() as f:
                    self.assertTrue(all(r["optimized"] == "0" for r in csv.DictReader(f)))
            np.testing.assert_allclose(read(path / "4.txt"), read(path / "27.txt"), rtol=0, atol=1e-10)

    def test_joint_registration(self):
        rng = np.random.default_rng(83)
        points = rng.uniform(-3, 3, (200, 3))
        exe = Path(__file__).parent.resolve() / "build/scan_map"
        with TemporaryDirectory() as d:
            path = Path(d)
            for i in range(6):
                scan = points - [0.03 * i, 0, 0] + rng.normal(0, 0.01, points.shape)
                write_scan(path, i, scan, 0)
            for model in ["icp", "gicp"]:
                with self.subTest(model=model):
                    cmd = [exe, d, "6", model, path / model]
                    if model == "gicp":
                        cmd.extend(["20", ".001", "--cauchy"])
                    subprocess.run([*cmd, "--joint"], check=True)
                    final = read(path / (model + ".txt"))
                    online = read(path / (model + "_online.txt"))
                    np.testing.assert_array_equal(final[0], np.eye(4))
                    np.testing.assert_array_equal(final[-1], online[-1])
                    self.assertGreater(np.linalg.norm(final[1:-1] - online[1:-1]), 1e-6)
                    np.testing.assert_allclose(
                        final[:, :3, 3], np.arange(6)[:, None] * [0.03, 0, 0], atol=0.01
                    )
                    with (path / (model + "_edges.csv")).open() as f:
                        edges = list(csv.DictReader(f))
                    groups = set()
                    totals = np.zeros(6)
                    for row in edges:
                        a, b = int(row["target"]), int(row["source"])
                        self.assertTrue(0 <= a < b < 6)
                        self.assertNotIn((a, b), groups)
                        groups.add((a, b))
                        totals[b] += int(row["matches"])
                    self.assertIn((0, 5), groups)
                    self.assertIn((1, 5), groups)
                    np.testing.assert_array_equal(totals[1:], np.full(5, len(points)))
                    with (path / (model + ".csv")).open() as f:
                        sizes = [int(r["map_points"]) for r in csv.DictReader(f)]
                    self.assertEqual(sizes, [i * len(points) for i in range(1, 7)])

    def test_motion(self):
        rng = np.random.default_rng(754)
        # Non-coplanar landmarks and a small, changing yaw per frame.
        points = rng.uniform(-8, 8, (700, 3))
        with TemporaryDirectory() as d:
            path = Path(d)
            poses = []
            for i in range(52):
                t = Quaternion(axis=[0, 0, 1], angle=0.003 * i).transformation_matrix
                t[:3, 3] = [0.03 * i, 0.007 * i, 0]
                poses.append(t)
                local = (points - t[:3, 3]) @ t[:3, :3]
                write_scan(path, i, local, 0.3)
            for mode in ["icp", "gicp"]:
                with self.subTest(mode=mode):
                    exe = Path(__file__).parent.resolve() / "build/scan_map"
                    cmd = [str(exe), d, str(len(poses)), mode, str(path / mode)]
                    if mode == "gicp":
                        cmd.extend(["20", "0.001"])
                    subprocess.run(cmd, check=True)
                    result = read(path / (mode + ".txt"))
                    self.assertEqual(result.shape, (52, 4, 4))
                    self.assertLess(
                        np.max(
                            np.linalg.norm(
                                result[:, :3, 3] - np.array(poses)[:, :3, 3], axis=1
                            )
                        ),
                        0.02,
                    )
                    self.assertLess(
                        np.abs(result[:, :3, :3] - np.array(poses)[:, :3, :3]).max(),
                        0.005,
                    )
            # Reject truncated scans instead of recording an identity step.
            (path / "000001.bin").write_bytes(b"bad")
            self.assertNotEqual(
                subprocess.run(cmd, capture_output=True, check=False).returncode, 0
            )


if __name__ == "__main__":
    unittest.main()
