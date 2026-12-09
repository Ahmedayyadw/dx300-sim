"""Lab 15: the economical PD (boom paper) driving the boom of the 8-DOF full upper-body model.

Model: dx300sim/flex8dof.py (official DX300LCA parameters, pose-dependent boom stiffness, relief
limits), controller and metrics: dx300sim/flex8dof_ctrl.py. Swing, arm and bucket are held by
their actuator loops; the boom moves between the start/target pairs of the boom labs.
New metrics on top of the paper's: bucket-tip error, peak boom pressure, peak boom-foot joint force,
arm and bucket oscillation.

Defaults (Lab 15b): boom cylinder friction + pump-flow limit and the paper's payload estimator are ON.
Lab 15 (first run, ideal plant): plant.boom_losses=false ctrl.estimator=false out_csv=rl/15_flex8dof_pd.csv

Usage (repo root):
  python rl/15_flex8dof_pd.py                        20 tuning moves, empty + full bucket
  python rl/15_flex8dof_pd.py scenarios.seed=123 scenarios.n=100 out_csv=rl/15_flex8dof_pd_new100.csv
"""
import csv
import os
import sys
import time

import hydra
import numpy as np
from omegaconf import DictConfig, OmegaConf

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]

from dx300sim import flex8dof_ctrl as C  # noqa: E402
from dx300sim.runlog import set_global_seed, start_run  # noqa: E402


@hydra.main(version_base=None, config_path="../configs", config_name="15_flex8dof_pd")
def main(cfg: DictConfig):
    set_global_seed(cfg.seed)
    run = start_run(cfg.name, OmegaConf.to_container(cfg, resolve=True), seed=cfg.seed)
    root = os.path.dirname(HERE)
    rows, t0 = [], time.time()
    for payload in cfg.payloads_kg:
        p = C.setup(payload_kg=payload, relief=cfg.relief, boom_losses=cfg.plant.boom_losses)
        ctrl = C.EconomicalPD(p, kp=cfg.ctrl.kp, kd=cfg.ctrl.kd, estimator=cfg.ctrl.estimator)
        for i, (s, tg) in enumerate(C.scenarios(cfg.scenarios.seed, cfg.scenarios.n)):
            m, _ = C.run_move(p, ctrl, s, tg, T=cfg.move.T, dt=cfg.move.dt)
            rows.append(dict(payload_kg=payload, move=i, start_deg=np.degrees(s), target_deg=np.degrees(tg),
                             **{k: float(v) for k, v in m.items()}))
            print(f"payload {payload:6.0f} kg  move {i:3d}: boom tip {m['err_boomtip_cm']:.2f} cm, "
                  f"{m['E_mech_kJ']:.1f} kJ, {m['p_boom_max_bar']:.0f} bar")
    with open(os.path.join(root, cfg.out_csv), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    summary = {}
    for payload in cfg.payloads_kg:
        r = [x for x in rows if x["payload_kg"] == payload]
        key = f"p{int(payload)}"
        summary[f"{key}_miss20_pct"] = 100*float(np.mean([x["err_boomtip_cm"] > 20 for x in r]))
        summary[f"{key}_err_mean_cm"] = float(np.mean([x["err_boomtip_cm"] for x in r]))
        summary[f"{key}_E_mean_kJ"] = float(np.mean([x["E_mech_kJ"] for x in r]))
        summary[f"{key}_p_max_bar"] = float(max(x["p_boom_max_bar"] for x in r))
        summary[f"{key}_R_max_kN"] = float(max(x["R_boomfoot_max_kN"] for x in r))
        summary[f"{key}_arm_osc_max_deg"] = float(max(x["arm_osc_deg"] for x in r))
    summary["wall_s"] = round(time.time() - t0, 1)
    run.finish(summary)
    for k, v in summary.items():
        print(f"{k:28s} {v:.2f}")


if __name__ == "__main__":
    main()
