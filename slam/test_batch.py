"""Check explicit-only constraints with a synthetic repeated scan."""

import subprocess
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np


class BatchTest(unittest.TestCase):
    def test_constraints(self):
        binaries = Path(__file__).resolve().parent / "build"
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            scans, cache = root / "scans", root / "cache"
            scans.mkdir()
            cache.mkdir()
            points = np.random.default_rng(42).normal(size=(300, 4)).astype("<f4")
            for i in range(3):
                points.tofile(scans / f"{i:06d}.bin")
            subprocess.run(
                [binaries / "prepare_kitti", scans, cache, "0", "20", ".001"],
                check=True,
            )
            cmd = [binaries / "slam", cache, "3"]
            subprocess.run(cmd, cwd=root, check=True)
            self.assertEqual((root / "loops.csv").read_text(), "target,source\n")
            self.assertEqual((root / "planes.txt").read_text(), "")
            self.assertEqual(
                (root / "registration.txt").read_text(), (root / "slam.txt").read_text()
            )
            pairs = root / "pairs"
            pairs.write_text("0 2\n")
            planes = root / "observations"
            planes.write_text("7 0 0 0 0 1\n7 0 1 0 0 1\n7 2 0 1 0 1\n7 2 1 1 0 1\n")
            subprocess.run(cmd + [pairs, planes], cwd=root, check=True)
            self.assertEqual((root / "loops.csv").read_text(), "target,source\n0,2\n")
            self.assertEqual(len((root / "planes.txt").read_text().splitlines()), 4)
            pairs.write_text("0 2\n0 2\n")
            self.assertNotEqual(
                subprocess.run(
                    cmd + [pairs], cwd=root, check=False, capture_output=True
                ).returncode,
                0,
            )


if __name__ == "__main__":
    unittest.main()
