import argparse
import csv
import json
from pathlib import Path

import numpy as np

from score_map import read, score

methods = ["icp", "gicp", "kiss"]
parser = argparse.ArgumentParser(
    description="Make an offline comparison of completed scan-to-map runs"
)
parser.add_argument("folders", nargs="+", type=Path)
parser.add_argument("--output", type=Path, default=Path("build"))
args = parser.parse_args()
args.output.mkdir(exist_ok=True, parents=True)
folders = args.folders


def align(x, ref):
    a = x - x.mean(0)
    b = ref - ref.mean(0)
    u, _, v = np.linalg.svd(a.T @ b)
    return a @ u @ np.diag([1, 1, np.linalg.det(u @ v)]) @ v + ref.mean(0)


records = []
data = []
for d in folders:
    if not all(c.isalnum() or c in "._-" for c in d.name):
        raise ValueError("use a plain folder name")
    rs = list(score(d, methods))
    records.extend(rs)
    ref = read(d / "reference.txt")[:, :3, 3]
    xyz = [ref] + [align(read(d / (s + ".txt"))[:, :3, 3], ref) for s in methods]
    for r, pts in zip(rs, xyz[1:]):
        assert (
            abs(r["ate_m"] - np.sqrt(np.mean(np.sum((pts - ref) ** 2, axis=1)))) < 1e-4
        )
    data.append({"rows": rs, "pts": np.round(np.asarray(xyz) - ref[0], 4).tolist()})
with open(args.output / "results.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=records[0])
    w.writeheader()
    w.writerows(records)
html = (
    (Path(__file__).parent / "tools/report.html.in")
    .read_text()
    .replace("DATAHERE", json.dumps(data, separators=(",", ":")))
)
(args.output / "scan-to-map.html").write_text(html)
