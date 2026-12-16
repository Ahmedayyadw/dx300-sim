"""B1 estimator cross-check using Cartesian force moments about the boom pivot."""

from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import numpy as np
import sympy as sp
from omegaconf import OmegaConf

from dx300sim import flex8dof_ctrl as C
from dx300sim import runlog
from tools.j1_b1 import KINDS, stress_moves
from tools.j1_checks import write
from tools.j1_link import case


@lru_cache
def rotation():
    # Out-of-plane contribution for a slender link rotating about the swing axis.
    phi, omega = sp.symbols("phi omega", real=True)
    kinetic = sp.cos(phi) ** 2 * omega**2 / 2
    return sp.lambdify((phi, omega), -sp.diff(kinetic, phi), "numpy")


def impulse(x, t, p, payload):
    length = p["L"]
    mass = p["m"].copy()
    mass[2] = C.with_payload(p, payload)["m"][2]
    dt = np.diff(t)[:, None]
    angle = np.cumsum(x[:, 1:4], axis=1)
    speed = np.cumsum(x[:, 5:8], axis=1)
    accel = np.diff(speed, axis=0) / dt
    # Trapezoidal moment quadrature with the same interval acceleration at both ends.
    lengths = np.tril(np.tile(length, (3, 1)), -1) + np.diag(p["lc"])
    total = 0.0
    for side in (slice(None, -1), slice(1, None)):
        phi = angle[side]
        w = speed[side]
        swing = x[side, 4, None]
        c, s = np.cos(phi), np.sin(phi)
        r, z = c @ lengths.T, s @ lengths.T
        ar = (-c * w * w - s * accel) @ lengths.T - (p["r0"] + r) * swing**2
        az = (-s * w * w + c * accel) @ lengths.T
        specific = r * (az + p["g"]) - z * ar + length**2 / 12 * (accel + rotation()(phi, swing))
        total += np.sum(dt * specific * mass) / 2
    return total


def moment_estimate(x, t, link, p):
    # Estimate from the held impulse without the generated M, G or h functions.
    zero = impulse(x, t, p, 0)
    full = impulse(x, t, p, C.PAYLOAD_FULL_KG)
    return (np.trapezoid(link, t) - zero) * C.PAYLOAD_FULL_KG / (full - zero)


def replay(job):
    return case(job, estimator=moment_estimate)


if __name__ == "__main__":
    cfg = OmegaConf.load("configs/15_flex8dof_pd.yaml")
    del cfg.hydra
    cfg = OmegaConf.merge(cfg, OmegaConf.load("configs/j1_link.yaml"))
    cfg.scenarios = OmegaConf.load("configs/j1_checks.yaml").b1
    cfg.plant.relief_cap = True
    cfg.moves = stress_moves()
    cfg.ctrl.type = "paired"
    cfg.out_csv = "rl/j1_moment.csv"
    cfg.modes = ["coupled"]
    runlog.set_global_seed(cfg.seed)
    run = runlog.start_run("j1_moment", cfg, cfg.seed)
    jobs = [(cfg, k, m, "coupled", cfg.fine_s) for k in KINDS for m in cfg.moves]
    jobs.extend((cfg, "lqr", m, "coupled", cfg.refine_s) for m in cfg.moves)
    with ProcessPoolExecutor(max_workers=cfg.workers) as pool:
        rows = list(pool.map(replay, jobs))
    write("moment", rows)
    run.finish({"cases": len(rows)})
