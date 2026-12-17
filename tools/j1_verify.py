"""Matched zero-residual regression. No training, result writes or run-log mutation."""

import numpy as np

from tools.j1_energy import cycle
from tools.j1_protocol import Protocol, config


def compare_pd(cfg, drive_kJ, payload_kg):
    from tools.j1_checks import CFG

    if cfg.initial_boom_span_rad or cfg.get("supply"):
        raise ValueError("Parity check requires the deterministic mechanical fixture")
    rows = cycle((cfg.soil, "total", CFG.swing_bar[0]), "pd")
    row = min(rows, key=lambda r: r["output_ms"])
    print("PD ledger", row, flush=True)
    np.testing.assert_allclose(
        [drive_kJ, payload_kg], [row["drive_kJ"], row["payload_kg"]], rtol=1e-6
    )
    if not row["passed"]:
        raise AssertionError("Mechanical residual exceeds L25 criterion")


def check():
    c = config()
    env = Protocol(c)
    _, shared = env.reset(seed=c.seed)
    print("Common dig", shared, flush=True)
    for i in range(env.decisions):
        _, _, done, trunc, info = env.step(np.zeros(1))
        if not info["controlled"] or trunc or done != (i == env.decisions - 1):
            raise AssertionError("Control schedule mismatch")
    print("Zero residual", env.history[-1], flush=True)
    compare_pd(c, env.env.work, info["collected_kg"])
    row = env.history[-1]
    np.testing.assert_allclose(
        [row["drive_kJ"], row["rms_rad"], row["shared_kg"]],
        [c.drive_kJ, c.angle_rad, row["payload_kg"]],
        rtol=1e-6,
    )


if __name__ == "__main__":
    check()
