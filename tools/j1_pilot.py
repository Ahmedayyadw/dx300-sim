"""Summarize complete pilot blocks by explicit ID, without selecting policies."""

import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


def summarize(paths):
    rows = []
    traces = []
    reference = None
    for folder in paths:
        cfg = json.loads((folder / "config.json").read_text())
        seed = cfg.pop("seed")
        if cfg["full"] or cfg["pilot_cycles"] != 1 or (reference and cfg != reference):
            raise ValueError("Require the same single-cycle pilot protocol")
        reference = cfg
        block = folder / "episode_0001"
        trace = pd.read_csv(block / "clay.csv")
        traces.append((seed, trace))
        for mode in ("training", "evaluation"):
            frame = pd.read_csv(block / f"{mode}.csv")
            assert len(frame) == 1 and frame.steps.iloc[0] == cfg["holds"]
            tracking = cfg["holds"] * (frame.rms_rad.iloc[0] / cfg["angle_rad"]) ** 2
            work = cfg["holds"] * frame.drive_kJ.iloc[0] / cfg["drive_kJ"]
            np.testing.assert_allclose(tracking + work, -frame.reward.iloc[0])
            if mode == "evaluation":
                np.testing.assert_allclose(frame.reward.iloc[0], trace.reward.sum())
            rows.append(
                dict(
                    run=folder.name,
                    seed=seed,
                    mode=mode,
                    tracking_cost=tracking,
                    drive_cost=work,
                    **frame.iloc[0].to_dict(),
                )
            )
    if sorted(i for i, _ in traces) != reference["seeds"]:
        raise ValueError("Missing or duplicated seed")
    return pd.DataFrame(rows), traces, reference


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("runs", type=Path, nargs="+")
    data, traces, c = summarize(parser.parse_args().runs)
    data.to_csv("rl/j1_pilot.csv", index=False)
    fig, axes = plt.subplots(2, 2, figsize=(9, 5), layout="constrained")
    for (seed, d), color in zip(traces, ["#006464", "#bb4715", "#524993"]):
        for ax, values in zip(
            axes.flat,
            [d.reward.cumsum(), np.rad2deg(d.boom_error_rad), d.drive_kJ, d.pressure_ratio],
        ):
            ax.plot(d.t_s, values, color=color, label=f"Seed {seed}", lw=1.3)
    for ax, y in zip(
        axes.flat,
        [
            "Accumulated reward",
            "Boom error (deg)",
            "Positive drive work (kJ)",
            "Peak pressure / setting",
        ],
    ):
        ax.set(xlabel="Cycle time (s)", ylabel=y)
        ax.grid(alpha=0.2)
    axes[0, 0].legend(frameon=False)
    axes[1, 1].axhline(1, ls=":", color="grey")
    fig.suptitle("L27   /   Deterministic clay evaluation after one training cycle")
    fig.savefig("rl/j1_pilot.pdf", metadata={"CreationDate": None})
    print(
        data.query("mode=='evaluation'")[["reward", "rms_rad", "drive_kJ", "peak_ratio"]].agg(
            ["mean", "std"]
        )
    )
