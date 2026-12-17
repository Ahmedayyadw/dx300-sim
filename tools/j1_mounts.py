"""Exchange the ESTIMATED aligned J1 assembly with the CAD frame adapter."""

import csv
import sys
from pathlib import Path

import numpy as np

from dx300sim import flex8dof as F
from dx300sim import flex8dof_pins as P
from tools.j1_checks import CFG


def export(path):
    p = F.params(bucket_L=CFG.bucket_m)
    g = p["pins_ab"]
    q = np.array([0.0, P.REF["boom"], g["q3_ref"], g["q4_ref"]])
    points = P.aligned_pins(q, p)
    points["A1"] = points.pop("A")
    with path.open("x") as stream:
        writer = csv.writer(stream)
        writer.writerow(["node", "radius_m", "z_m"])
        for k in sorted(points):
            writer.writerow([k, *(points[k] + [p["r0"], p["z0"]])])
    return p, q


if __name__ == "__main__":
    export(Path(sys.argv[1]))
