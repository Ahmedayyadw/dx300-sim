"""Non-uniqueness and downstream-force test for the identified L23 pins (new, read-only).

For Tikhonov weights and starting points, refits the arm/bucket pins with tools/l23_pin_fit.py,
then evaluates static cylinder forces at the held poses of the no-swing cycle (joint angles
fixed from the Python sim, so only the pins change). Writes JSON; commits nothing.
Usage: python -m tools.l23_nonuniq --out runs/l23-nonuniq-20261219/results.json
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from dx300sim import flex8dof as F  # noqa: E402
from dx300sim import flex8dof_dyn as fd  # noqa: E402
from tools import l23_pin_fit as L  # noqa: E402

LAMS = [0.0, 0.01, 0.05, 0.2]
SEEDS = [1, 2, 3, 4]  # plus Design A as start 0
PERT = 0.15


def starts(x0):
    out = [("designA", x0.copy())]
    for s in SEEDS:
        rng = np.random.default_rng(s)
        out.append((f"seed{s}", x0 + rng.uniform(-PERT, PERT, x0.size)))
    return out


def held_poses():
    """Held poses of the no-swing cycle, excluding t = 2.0 s (open, see rl/j1_crosscheck_table.md)."""
    z = np.load(ROOT / "rl" / "3d4_py_nopayload_noswing.npz")
    held = np.loadtxt(ROOT / "rl" / "3d4_static_check_simscape.csv", delimiter=",")
    qs = []
    for row in held:
        tt = row[0]
        if abs(tt - 2.0) < 1e-6:
            continue
        i = int(np.argmin(abs(z["t"] - tt)))
        q = z["q"][i].copy()
        q[0] = 0.0
        qs.append((float(tt), q))
    return qs


def cyl_forces(q, pins, p):
    """Static cylinder forces [kN] (boom, arm, bucket) at joint angles q with the given pins."""
    qp = L.with_pins(p, pins)
    arms = np.array([F.boom_cyl(q[1], qp)[1], F.arm_cyl(q[2], qp)[1], F.bucket_cyl(q[3], qp)[1]])
    return fd.G(q, qp["P"])[1:] / arms / 1e3


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--max-nfev", type=int, default=300)
    args = ap.parse_args()
    p = F.params()
    x0 = L.pack(p["pins_ab"])
    poses = held_poses()
    results = []
    for lam in LAMS:
        for name, xs in starts(x0):
            r = L.fit(max_nfev=args.max_nfev, lam=lam, start=xs)
            pins = r["pins"]
            forces = [cyl_forces(q, pins, p).tolist() for _, q in poses]
            row = dict(
                lam=lam,
                start=name,
                converged=r["converged"],
                status=r["status"],
                cost=r["cost"],
                arm_min=r["arm_min"],
                arm_max=r["arm_max"],
                bkt_min=r["bkt_min"],
                bkt_max=r["bkt_max"],
                reach=r["reach"],
                reach_stroke=r["reach_stroke"],
                pins={k: [float(v[0]), float(v[1])] for k, v in pins.items()},
                forces_kN=forces,
            )
            results.append(row)
            print(json.dumps({k: row[k] for k in ("lam", "start", "converged", "cost", "arm_min", "arm_max", "bkt_min", "bkt_max")}), flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(dict(poses_t=[t for t, _ in poses], results=results), indent=1))
    print("wrote", args.out)


if __name__ == "__main__":
    main()
