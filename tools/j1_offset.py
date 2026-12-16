"""Explain terminal residual action on recorded R1 states without changing the trajectory."""

import argparse
from pathlib import Path

import numpy as np

from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_dyn as D
from dx300sim.flex8dof_env import FlexBoomResidualEnv
from tools.j1_checks import CFG, write


def terminal(x, target, p, estimate, request):
    env = FlexBoomResidualEnv()
    env.reset(seed=CFG.seed)
    ctrl = env.pd_base
    ctrl.m_hat = estimate
    q = x[:4]
    pd = ctrl(x, target, p)
    gravity = D.G(q, ctrl._P(p, estimate))[1]
    low, high = F.relief_limits(q, p)
    applied = np.clip(pd, low[1], high[1])
    return dict(
        error_deg=np.degrees(target - q[1]),
        speed_rad_s=x[5],
        pd_feedback_kNm=(pd - gravity) / 1000,
        residual_kNm=(request - applied) / 1000,
        gravity_kNm=gravity / 1000,
        command_kNm=request / 1000,
        pd_clipped=bool(pd != applied),
    )


def main(folder):
    scenarios = C.scenarios(**CFG.b1)
    rows = []
    for path in sorted(folder.glob("*/pd_*_baseline_transmitted_0.0_1.0_1.0.npz")):
        move = int(path.stem.split("_")[1])
        start, target = scenarios[move]
        with np.load(path) as h:
            np.testing.assert_allclose(h["x"][0, 0, 1], start)
            p = C.setup(C.PAYLOAD_FULL_KG, boom_losses=True)
            result = terminal(h["x"][-1, 0], target, p, h["estimate"][-1], h["command"][-1])
            rows.append(
                dict(policy_seed=int(path.parent.name), move=move, t_s=h["t"][-1, 0], **result)
            )
    if not rows:
        raise FileNotFoundError("Supply a completed j1_residual run directory")
    write("offset", rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    main(parser.parse_args().folder)
