"""W01-05 paired initial dig. Diagnostic only, no training or production changes."""

import argparse
import json

import numpy as np
from scipy.integrate import solve_ivp

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_pins as P
from dx300sim.j1_cycle_env import CycleEnv
from tools.j1_energy import storage
from tools.j1_protocol import config
from tools.j1_screen import inspect_sample


def applied(q, p, cartesian):
    if not cartesian:
        return p
    return dict(p, tau_ext=np.r_[0, B.kin(q, p)[2].T @ p["F_tip_ext"]])


def soil_work(a, b, p, cartesian):
    if not cartesian:
        return p["tau_ext"] @ (b - a)
    return p["F_tip_ext"] @ (B.kin(b, p)[0] - B.kin(a, p)[0])


def dig_steps(env, parts):
    """Keep the original control-grid phase switch across all contact grids."""
    for i in range(env.n):
        if env.ref.segment_at(i * env.dt + 1e-9)["name"] != "dig":
            return i * parts
    return env.n * parts


def run(parts, cartesian, refinement=1):
    cfg = config()
    env = CycleEnv(cfg)
    env.reset(seed=cfg.seed)
    h = env.dt / parts
    samples = C.samples(h, env.dt / env.samples / refinement)
    x = env.x.copy()
    p = C.with_payload(env.base, env.payload)
    initial = storage(x, p)
    transferred = soil = gross = net = peak = ratio = mismatch = 0.0
    first = None
    k = 0

    def command(t, y, plant):
        return env.pd.actuator_loop(t, y, env.base, env.ref)

    steps = dig_steps(env, parts)
    while k < steps:
        t0 = k * h
        tau = env.soil.step(x, env.ref(t0)[1], p, h)
        before = storage(x, p)
        p = C.with_payload(env.base, env.soil.m_s)
        p.update(tau_fn=command, tau_ext=tau, F_tip_ext=env.soil.F_tip.copy())
        transferred += storage(x, p) - before
        grid = np.linspace(t0, t0 + h, samples + 1)
        sol = solve_ivp(
            lambda t, y: F.dyn(t, y, applied(y[:4], p, cartesian)),
            (grid[0], grid[-1]),
            x,
            t_eval=grid[1:],
            method="Radau",
            rtol=cfg.rtol,
            atol=cfg.atol,
        )
        C.check_solution(sol, grid[1:])
        rates = []
        for t, y in zip(grid, np.vstack([x, sol.y.T]), strict=True):
            pp = applied(y[:4], p, cartesian)
            flow, kw, _, _, pressure = inspect_sample(t, y, pp)
            peak = max(peak, flow)
            ratio = max(ratio, pressure)
            if first is None and flow > p["Q"] * 60000:
                first = t
            _, v, _, w = y.reshape(4, 4)
            power, loss = F.drive_power(t, y, pp)
            rates.append(
                (kw, power.sum() - loss.sum() - w @ p["B"] @ w - (w - v) @ p["D"] @ (w - v))
            )
        work, drive = np.trapezoid(rates, grid, axis=0)
        gross += work
        net += drive
        end = sol.y[:, -1]
        soil += soil_work(x[:4], end[:4], p, cartesian)
        _, extra = P.pitch_couples(end, applied(end[:4], p, cartesian))
        mismatch = max(mismatch, max(abs(extra)))
        x = end
        k += 1
    if not k:
        raise ValueError("Expected initial dig")
    return dict(
        hold_ms=h * 1000,
        cartesian=cartesian,
        end_s=k * h,
        payload_kg=env.soil.m_s,
        gross_kJ=gross,
        soil_J=soil,
        mass_J=transferred,
        peak_lpm=peak,
        first_s=first,
        peak_link_ratio=ratio,
        peak_end_mismatch_Nm=mismatch,
        residual_J=net + soil + transferred - (storage(x, p) - initial),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parts", type=int, choices=(1, 2, 4, 8), required=True)
    parser.add_argument("--refinement", type=int, choices=(1, 2, 4), default=1)
    args = parser.parse_args()
    if args.parts == 8 and args.refinement == 1:
        parser.error("Use --refinement 2 or 4 for the 6.25 ms contact grid")
    for mode in (False, True):
        print(json.dumps(run(args.parts, mode, args.refinement), allow_nan=False), flush=True)
