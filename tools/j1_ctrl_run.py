"""One J1 controller run on the cycle described by a config file. Writes one JSON line.

python -m tools.j1_ctrl_run --controller pd --soil clay --out runs/j1-ctrl/clay_pd.json
"""

import argparse
import json
import subprocess
import time
import traceback
from pathlib import Path

from omegaconf import OmegaConf
from scipy.integrate import trapezoid

from dx300sim import j1_controllers as J
from dx300sim.j1_cycle_env import CycleEnv
from tools.j1_retime import (
    SOILS,
    RetimedReference,
    retime_config,
    simulate_cycle,
    strict_supply,
)

CYCLE = "configs/j1_ctrl_cycle.yaml"


def git_state():
    def git(*args):
        return subprocess.run(
            ["git", *args], capture_output=True, text=True, check=True
        ).stdout.strip()

    return dict(
        git_head=git("rev-parse", "--short", "HEAD"),
        git_dirty=bool(git("status", "--porcelain", "-uno")),
    )


def run(kind, soil, cycle, gains, threshold_pct=1.5):
    """Simulate and return the result row (summary, controller metrics, hydraulic work, flags)."""
    cfg = retime_config()
    cfg.soil = soil
    env = CycleEnv(cfg)
    controller = J.Controller(kind, gains, env.base, env.dt)
    summary, trace = simulate_cycle(
        cfg,
        RetimedReference(env.ref, factor=cycle.factor, segments=("dig",)),
        cartesian=cycle.cartesian,
        contact_parts=cycle.contact_parts,
        supply=strict_supply(cycle.eff, cycle.aux_kw, share=cycle.supply_mode == "share"),
        record_trace=True,
        target_payload_kg=cycle.target_payload_kg,
        stop_ramp_s=cycle.stop_ramp_s,
        diagnose_strict=True,
        soil_after_stop=cycle.soil_after_stop,
        exit_phase=cycle.exit_phase,
        exit_s=cycle.exit_s,
        exit_clearance_m=cycle.exit_clearance_m,
        post_stop_mode=cycle.post_stop_mode,
        post_stop_veps=cycle.post_stop_veps,
        controller=controller,
    )
    work = {}
    for name, key in (("independent", "ind_kw"), ("common", "common_kw")):
        work[f"E_hyd_{name}_kJ"] = float(trapezoid(trace[key], trace["t_s"]))
        tonnes = summary["payload_kg"] / 1000.0
        work[f"E_hyd_{name}_kJ_per_t"] = work[f"E_hyd_{name}_kJ"] / tonnes if tonnes > 0 else None
    return dict(
        **J.run_flags(summary, cycle.preliminary, threshold_pct),
        controller=kind,
        soil=soil,
        cycle=OmegaConf.to_container(cycle),
        tracking=controller.metrics(),
        **work,
        **summary,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controller", choices=("baseline", *J.LAWS), required=True)
    parser.add_argument("--soil", choices=SOILS, required=True)
    parser.add_argument("--cycle", default=CYCLE)
    parser.add_argument("--gains", default=J.CONFIG)
    parser.add_argument("--max-overshoot-pct", type=float, default=1.5)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    started = time.perf_counter()
    try:
        row = run(
            args.controller,
            args.soil,
            OmegaConf.load(args.cycle),
            J.load_gains(args.gains),
            args.max_overshoot_pct,
        )
    except Exception as exc:  # noqa: BLE001 - recorded in the output file, non-zero exit
        row = dict(
            controller=args.controller,
            soil=args.soil,
            error=f"{type(exc).__name__}: {exc}",
            error_tb=traceback.format_exc(),
        )
    row.update(git_state(), wall_s=time.perf_counter() - started)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(row) + "\n")
    print(json.dumps({k: row.get(k) for k in ("controller", "soil", "error", "wall_s")}))
    if "error" in row:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
