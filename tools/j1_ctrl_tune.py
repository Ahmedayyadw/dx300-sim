"""Tune the J1 controllers once, on the reference cycle with NO soil, then freeze the gains.

Screen: run PD, LQR and ADRC on the unretimed cycle without soil forces and without collected
payload, at rungs of LADDER (nominal -3 dB bandwidth, per joint).

    python -m tools.j1_ctrl_tune screen --rungs 0 --controller pd --out runs/j1-ctrl-tune/0_pd.json
    python -m tools.j1_ctrl_tune freeze --runs runs/j1-ctrl-tune  # writes the config

Selection (on each joint the same bandwidth for the three laws): the highest rung that passes on all
joints together (all laws finish, no saturation outside the dig); then, keeping earlier raises,
one rung higher joint by joint (bucket, arm, boom, swing) wherever every law still passes and that
joint's max error drops.
"""

import argparse
import json
import traceback
from pathlib import Path

import numpy as np
from omegaconf import OmegaConf

from dx300sim import flex8dof_dyn as fd
from dx300sim import j1_controllers as J
from dx300sim.j1_cycle_env import CycleEnv
from tools import j1_retime as R

# 3.83 rad/s is the bandwidth of the economical boom PD (wn 1.7 rad/s, damping 0.85).
BASE = 3.83
LADDER = tuple(BASE * f for f in (1.0, 1.5, 2.0, 3.0, 4.0))
RAISE_ORDER = ("bucket", "arm", "boom", "swing")
DESIGN_POSE = (0.0, 0.3, np.radians(-80.0), np.radians(-60.0))  # B1 arm / bucket pose


class NoSoil:
    """Stands in for bucket_soil.SoilContact: no force, nothing collected."""

    z_surf, m_s, V = None, 0.0, 0.0

    def __init__(self, key):
        self.F_tip = np.zeros(2)

    def step(self, *args, **kwargs):
        return np.zeros(4)


def inertia(base):
    """Link plus actuator inertia of each joint at the design pose, empty bucket."""
    return np.diag(fd.M(np.array(DESIGN_POSE), base["P"])) + np.diag(base["J"])


def screen(kind, bandwidth):
    """One no-soil cycle. bandwidth: per joint [rad/s]."""
    cfg = R.retime_config()
    env = CycleEnv(cfg)
    gains = dict(bandwidth=bandwidth, inertia=inertia(env.base), **J.design(bandwidth))
    controller = J.Controller(kind, gains, env.base, env.dt)
    real = R.B.SoilContact
    R.B.SoilContact = NoSoil
    try:
        summary = R.simulate_cycle(cfg, env.ref, cartesian=True, controller=controller)
    finally:
        R.B.SoilContact = real
    m = controller.metrics()
    controlled = [v for name, v in m["segments"].items() if name != "dig"]
    return dict(
        completed=summary["strict_error"] is None,
        error=summary["strict_error"],
        max_deg={j: max(s["max_deg"][j] for s in controlled) for j in J.JOINTS},
        saturation_s={j: sum(s["saturation_s"][j] for s in controlled) for j in J.JOINTS},
        metrics=m,
        gross_kJ=summary["gross_kJ"],
        peak_lpm=summary["peak_lpm"],
    )


def _passes(rows, rungs):
    """All three laws finished the cycle and no joint saturated outside the dig."""
    here = [rows.get((rungs, law)) for law in J.LAWS]
    return all(r and r.get("completed") and not any(r["saturation_s"].values()) for r in here)


def base_rung(rows):
    """Highest rung that passes when every joint uses it."""
    good = [i for i in range(len(LADDER)) if _passes(rows, (i,) * 4)]
    if not good:
        raise SystemExit("no common rung passes: direct torque needs review")
    return good[-1]


class NeedRuns(Exception):
    def __init__(self, rungs):
        super().__init__(f"run these first: --rungs {' '.join(map(str, rungs))} for {J.LAWS}")
        self.rungs = rungs


def raised(rows, base):
    """Start at the common rung; try one rung higher joint by joint, keeping earlier raises, in
    order of increasing inertia.
    Keep a raise if every law passes and that joint's max error drops."""
    chosen = (base,) * 4
    for joint in RAISE_ORDER:
        j = J.JOINTS.index(joint)
        up = tuple(r + (i == j) for i, r in enumerate(chosen))
        if any((up, law) not in rows for law in J.LAWS):
            raise NeedRuns(up)
        if _passes(rows, up) and all(
            rows[up, law]["max_deg"][joint] < rows[chosen, law]["max_deg"][joint] for law in J.LAWS
        ):
            chosen = up
    return chosen


def load_rows(folder):
    rows = {}
    for file in sorted(Path(folder).glob("*.json")):
        row = json.loads(file.read_text())
        rows[tuple(row["rungs"]), row["controller"]] = row
    return rows


def freeze(folder, path):
    rows = load_rows(folder)
    try:
        rungs = raised(rows, base_rung(rows))
    except NeedRuns as need:
        raise SystemExit(str(need)) from None
    print("chosen rungs", rungs)
    bandwidth = np.array([LADDER[i] for i in rungs])

    def numbers(values):
        return [float(f"{v:.6g}") for v in values]

    base = CycleEnv(R.retime_config()).base
    cfg = dict(bandwidth=numbers(bandwidth), inertia=numbers(inertia(base)))
    for law, gains in J.design(bandwidth).items():
        cfg[law] = {name: numbers(v) for name, v in gains.items()}
    text = (
        "# FROZEN J1 controller gains, order swing, boom, arm, bucket.\n"
        "# Written by tools/j1_ctrl_tune.py"
        " from a no-soil screen. Do not retune on soil results.\n"
        "# Rule: equal nominal -3 dB bandwidth per joint for PD, LQR and ADRC.\n"
    )
    Path(path).write_text(text + OmegaConf.to_yaml(OmegaConf.create(cfg)))
    print(text + OmegaConf.to_yaml(OmegaConf.create(cfg)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    s = sub.add_parser("screen")
    s.add_argument(
        "--rungs", type=int, nargs="+", choices=range(len(LADDER)), required=True, help="1 or 4"
    )
    s.add_argument("--controller", choices=J.LAWS, required=True)
    s.add_argument("--out", type=Path, required=True)
    f = sub.add_parser("freeze")
    f.add_argument("--runs", type=Path, required=True)
    f.add_argument("--config", type=Path, default=Path(J.CONFIG))
    args = parser.parse_args()
    if args.command == "freeze":
        freeze(args.runs, args.config)
        return
    rungs = args.rungs * 4 if len(args.rungs) == 1 else args.rungs
    if len(rungs) != 4:
        parser.error("--rungs takes 1 or 4 values")
    bandwidth = [LADDER[i] for i in rungs]
    try:
        row = screen(args.controller, np.array(bandwidth))
    except Exception as exc:  # noqa: BLE001 - an unstable rung is a result
        row = dict(
            completed=False, error=f"{type(exc).__name__}: {exc}", error_tb=traceback.format_exc()
        )
    row.update(rungs=rungs, controller=args.controller, bandwidth=bandwidth)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(row) + "\n")


if __name__ == "__main__":
    main()
