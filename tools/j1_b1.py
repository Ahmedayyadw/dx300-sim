"""Audit the historical B1 controller signals on paired stress cases."""

import csv
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from omegaconf import OmegaConf
from scipy.integrate import trapezoid

from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import runlog
from tools.j1_checks import write

KINDS = ("pd", "lqr", "adrc")


def baseline(kind, cap):
    suffix = "_cap" if cap else ""
    with open(f"rl/b1_{kind}_new100_variants{suffix}.csv") as f:
        return {int(r["move"]): r for r in csv.DictReader(f) if r["variant"] == "baseline"}


def stress_moves():
    def extreme(r):
        return max(abs(float(r[k])) for k in ("p_boom_min_bar", "p_boom_max_bar"))

    return sorted({int(max(baseline(k, False).values(), key=extreme)["move"]) for k in KINDS})


def replay(job):
    kind, move, config = job
    old = baseline(kind, True)[move]
    c = config.ctrl
    c.type = kind
    start, target = C.scenarios(config.scenarios.seed, config.scenarios.n)[move]
    np.testing.assert_allclose(
        np.degrees([start, target]), [float(old["start_deg"]), float(old["target_deg"])]
    )
    p = C.setup(
        float(old["payload_kg"]),
        config.relief,
        config.plant.boom_losses,
        config.plant.arm_bucket_pins,
    )
    p["relief_cap"] = config.plant.relief_cap
    ctrl = C.make_ctrl(p, c)
    metrics, (t, states) = C.run_move(p, ctrl, start, target, **config.move)
    comparison = {}
    passed = True
    for key in ("E_mech_kJ", "err_boomtip_cm", "p_boom_max_bar", "p_boom_min_bar", "m_hat_end_kg"):
        comparison["delta_" + key] = metrics[key] - float(old[key])
        passed &= bool(np.isclose(metrics[key], float(old[key]), rtol=1e-6, atol=1e-6))
    # Reconstruct the two measurements on the SAME frozen plant states.
    shadow = C.make_ctrl(p, c)
    ctrl.reset()
    raw = dict(p, relief_cap=False)
    delta, clipped, mass, cmd = [], [], [], []
    stride = round(config.move.dt / (t[1] - t[0]))
    for i in range(0, len(t) - 1, stride):
        request = ctrl(states[i], target, p)
        other = shadow(states[i], target, p)
        mass.append(ctrl.m_hat - shadow.m_hat)
        cmd.append(request - other)
        sensor = []
        for state in states[i : i + stride + 1]:
            q, v, u, w = state.reshape(4, 4)
            lo, hi = F.relief_limits(q, p)
            clipped.append(request - np.clip(request, lo[1], hi[1]))
            sensor.append([F.spring_torque(q, v, u, w, model)[1] for model in (raw, p)])
        grid = t[i : i + stride + 1]
        b, a = trapezoid(sensor, grid, axis=0) / (grid[-1] - grid[0])
        if hasattr(ctrl, "applied"):
            for model, command in [(ctrl, request), (shadow, other)]:
                delivered = [
                    np.clip(command, *[u[1] for u in F.relief_limits(y[:4], p)])
                    for y in states[i : i + stride + 1]
                ]
                model.applied(command, trapezoid(delivered, grid) / (grid[-1] - grid[0]))
        ctrl.measured(a)
        shadow.measured(b)
        delta.append(a - b)
    np.testing.assert_allclose(ctrl.m_hat, metrics["m_hat_end_kg"])
    durations = trapezoid(
        (np.reshape(clipped, (-1, stride + 1)) != 0).astype(float), t[: stride + 1], axis=1
    )
    return dict(
        controller=kind,
        historical_match=passed,
        **comparison,
        move=move,
        payload_kg=old["payload_kg"],
        start_deg=old["start_deg"],
        target_deg=old["target_deg"],
        command_clip_s=sum(durations),
        peak_command_gap_kNm=max(abs(np.array(clipped))) / 1000,
        peak_measurement_gap_kNm=max(abs(np.array(delta))) / 1000,
        peak_shadow_mass_gap_kg=max(abs(np.array(mass))),
        peak_shadow_command_gap_kNm=max(abs(np.array(cmd))) / 1000,
    )


if __name__ == "__main__":
    cfg = OmegaConf.load("configs/15_flex8dof_pd.yaml")
    del cfg.hydra  # Output-directory interpolation requires the Hydra launcher.
    cfg.scenarios = OmegaConf.load("configs/j1_checks.yaml").b1
    cfg.plant.relief_cap = True
    cfg.variants = ["baseline"]
    cfg.openblas_num_threads = os.getenv("OPENBLAS_NUM_THREADS")
    output = {None: "b1_default", "1": "b1"}[cfg.openblas_num_threads]
    output += "_v2"
    cfg.out_csv = f"rl/j1_{output}.csv"
    cfg.ctrl.type = "paired"
    cfg.moves = stress_moves()
    runlog.set_global_seed(cfg.seed)
    run = runlog.start_run("j1_" + output, cfg, cfg.seed)
    with ProcessPoolExecutor(max_workers=cfg.workers) as pool:
        rows = list(pool.map(replay, [(k, m, cfg) for k in KINDS for m in cfg.moves]))
    write(output, rows)
    run.finish(
        {
            "cases": len(rows),
            "failed_replays": sum(not r["historical_match"] for r in rows),
            "peak_gap_kg": float(max(r["peak_shadow_mass_gap_kg"] for r in rows)),
        }
    )
