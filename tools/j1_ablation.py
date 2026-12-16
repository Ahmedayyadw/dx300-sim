"""Replay historical B1 states with isolated observation changes. No feedback to plant."""

import argparse
from pathlib import Path

import numpy as np

from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_dyn as D
from tools.j1_checks import write
from tools.j1_link import fit


def replay(t, x, torque, p, subtract):
    ctrl = C.EconomicalPD(p, estimator=True)
    if not np.allclose(t[:, -1] - t[:, 0], ctrl.dt) or not np.allclose(t[1:, 0], t[:-1, -1]):
        raise ValueError("Mismatch with estimator hold")
    nominal = dict(p, boom_losses=subtract)
    estimates = []
    for state, signal in zip(x[:, 0], torque, strict=True):
        ctrl(state, state[1], nominal)
        estimates.append(ctrl.m_hat)
        ctrl.measured(np.mean(signal))
    return np.array(estimates)


def main(folder):
    rows = []
    files = sorted(folder.glob("*_baseline_raw_0.0_1.0*.npz"))
    if not files:
        raise FileNotFoundError("Specify the run directory created by tools.j1_matrix")
    for path in files:
        ctrl, move = path.stem.split("_")[:2]
        with np.load(path) as h:
            t, x, mass = h["t"], h["x"], h["mass"]
            np.testing.assert_allclose(mass, C.PAYLOAD_FULL_KG)
            p = C.setup(C.PAYLOAD_FULL_KG)
            signals = {}
            for source in ("raw", "link"):
                for subtract in (True, False):
                    key = source + ("_subtract" if subtract else "_direct")
                    signals[key] = replay(t, x, h[source], p, subtract)
            np.testing.assert_allclose(signals["raw_subtract"], h["estimate"], atol=1e-8, rtol=0)
            base = C.EconomicalPD(p, estimator=True)
            q = x[0, 0, :4]
            info = (
                base.dt
                * (D.G(q, C.with_payload(p, 1)["P"])[1] - D.G(q, C.with_payload(p, 0)["P"])[1])
            ) ** 2
            m = base.m_hat
            history = []
            for a, b in zip(h["leverage"], h["residual"], strict=True):
                history.append(m)
                m, info = fit(m, info, a, b, base.alpha)
                m = np.clip(m, 0, 2 * C.PAYLOAD_FULL_KG)
            signals["weighted_link"] = np.array(history)
            for label, v in signals.items():
                rows.append(
                    dict(
                        controller=ctrl,
                        move=move,
                        estimator=label,
                        rmse_kg=np.sqrt(np.mean((v - mass) ** 2)),
                        peak_kg=max(abs(v - mass)),
                        last_bias_kg=v[-1] - mass[-1],
                    )
                )
    write("ablation", rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    main(parser.parse_args().folder)
