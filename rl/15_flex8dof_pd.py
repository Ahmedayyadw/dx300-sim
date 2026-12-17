"""Lab 15: the economical PD (boom paper) driving the boom of the 8-DOF full upper-body model.

Model: dx300sim/flex8dof.py (official DX300LCA parameters, pose-dependent boom stiffness, relief
limits), controller and metrics: dx300sim/flex8dof_ctrl.py. Swing, arm and bucket are held by
their actuator loops; the boom moves between the start/target pairs of the boom labs.
New metrics on top of the paper's: bucket-tip error, peak boom pressure, peak boom-foot joint force,
arm and bucket oscillation.

Defaults (Lab 15b): boom cylinder friction + pump-flow limit and the paper's payload estimator are ON.
Lab 15 (first run, ideal plant): plant.boom_losses=false ctrl.estimator=false out_csv=rl/15_flex8dof_pd.csv

Lab 15c (full evaluation): scenarios.seed=123 scenarios.n=100 variants=[baseline,fill_half,fill,dump]
  out_csv=rl/15c_flex8dof_pd_new100.csv

Usage (repo root):
  python rl/15_flex8dof_pd.py                        20 tuning moves, empty + full bucket
  python rl/15_flex8dof_pd.py scenarios.seed=123 scenarios.n=100 out_csv=rl/15_flex8dof_pd_new100.csv
"""
import csv
import multiprocessing as mp
import os
import sys
import time

import hydra
import numpy as np
from omegaconf import DictConfig, OmegaConf

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]

from dx300sim import flex8dof as F  # noqa: E402
from dx300sim import flex8dof_ctrl as C  # noqa: E402
from dx300sim.runlog import set_global_seed, start_run  # noqa: E402
sys.path.insert(0, HERE)
from lab09_common import e_pump_J  # noqa: E402


VARIANTS = {"baseline": (2286.0, None), "fill_half": (1143.0, (5.0, 2286.0)),
            "fill": (0.0, (5.0, 2286.0)), "dump": (2286.0, (5.0, 0.0))}


def one(job):
    """One move; job = (label, payload0, step, i, start, target, cfg dict)."""
    label, payload, step, i, s, tg, c = job
    p = C.setup(payload_kg=payload, relief=c["relief"], boom_losses=c["plant"]["boom_losses"],
                arm_bucket_pins=c["plant"].get("arm_bucket_pins", False))
    p['relief_cap'] = bool(c["plant"].get("relief_cap", False))   # opt-in: oil column capped at the relief torque
    ctrl = C.make_ctrl(p, c["ctrl"])     # pd (default) | lqr | adrc (Lab B1)
    m, _ = C.run_move(p, ctrl, s, tg, T=c["move"]["T"], dt=c["move"]["dt"], payload_step=step)
    # boom-paper pump energy (rl/lab09_common.e_pump_J), same definition as the Lab 12 / 19 evaluations
    e_pump = e_pump_J({"W_pos_J": m.pop("W_pos_J"), "vol_m3": m.pop("vol_m3")}) / 1e3
    return dict(ctrl=c["ctrl"].get("type", "pd"), variant=label, payload_kg=payload, move=i, start_deg=float(np.degrees(s)),
                target_deg=float(np.degrees(tg)), **{k: float(v) for k, v in m.items()}, E_pump_kJ=float(e_pump))


@hydra.main(version_base=None, config_path="../configs", config_name="15_flex8dof_pd")
def main(cfg: DictConfig):
    set_global_seed(cfg.seed)
    c = OmegaConf.to_container(cfg, resolve=True)
    run = start_run(cfg.name, c, seed=cfg.seed)
    root = os.path.dirname(HERE)
    cases = ([(v, *VARIANTS[v]) for v in cfg.variants] if cfg.variants
             else [(f"const_{int(x)}", float(x), None) for x in cfg.payloads_kg])
    scen = C.scenarios(cfg.scenarios.seed, cfg.scenarios.n)
    jobs = [(lab, pay, step, i, s, tg, c) for lab, pay, step in cases for i, (s, tg) in enumerate(scen)]
    t0 = time.time()
    with mp.Pool(cfg.workers) as pool:
        rows = pool.map(one, jobs)
    with open(os.path.join(root, cfg.out_csv), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    summary = {}
    relief_bar = F.params()["relief"] / 1e5     # model main relief, 323.6 bar
    for lab, _, _ in cases:
        r = [x for x in rows if x["variant"] == lab]
        e = np.array([x["err_boomtip_cm"] for x in r])
        summary[f"{lab}_miss20_pct"] = 100*float(np.mean(e > 20))
        summary[f"{lab}_err_mean_cm"] = float(e.mean())
        summary[f"{lab}_err_p95_cm"] = float(np.percentile(e, 95))
        summary[f"{lab}_E_mean_kJ"] = float(np.mean([x["E_mech_kJ"] for x in r]))
        summary[f"{lab}_E_pump_mean_kJ"] = float(np.mean([x["E_pump_kJ"] for x in r]))
        summary[f"{lab}_p_max_bar"] = float(max(x["p_boom_max_bar"] for x in r))
        summary[f"{lab}_over_relief_pct"] = 100*float(np.mean([max(x["p_boom_max_bar"], -x["p_boom_min_bar"]) > relief_bar for x in r]))
        summary[f"{lab}_R_max_kN"] = float(max(x["R_boomfoot_max_kN"] for x in r))
        summary[f"{lab}_buckettip_max_cm"] = float(max(x["err_buckettip_cm"] for x in r))
        summary[f"{lab}_arm_osc_max_deg"] = float(max(x["arm_osc_deg"] for x in r))
    summary["wall_s"] = round(time.time() - t0, 1)
    run.finish(summary)
    for k, v in summary.items():
        print(f"{k:32s} {v:.2f}")


if __name__ == "__main__":
    main()
