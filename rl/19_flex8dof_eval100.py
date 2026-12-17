"""Lab 19: final evaluation of trained Lab 16 SAC models on 100 unseen moves (seed 123, full bucket).

Each model's env settings (plain/residual, w_energy, payload, pins) are read from its run's config.json,
so the evaluation uses exactly the training environment. Same metrics as Lab 16, plus the 95th-percentile
error, so the rows compare directly with PD (rl/15d) and BC (Lab 17 eval).

Usage (repo root):
  python rl/19_flex8dof_eval100.py "models=[runs/<id1>,runs/<id2>]"
"""
import csv
import importlib.util
import json
import os
import sys

import hydra
import numpy as np
from omegaconf import DictConfig, OmegaConf

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [HERE, ROOT]

from dx300sim import flex8dof_ctrl as C  # noqa: E402
from dx300sim import flex8dof_pump as PU  # noqa: E402
from lab09_common import e_pump_J  # noqa: E402
from dx300sim.runlog import set_global_seed, start_run  # noqa: E402

_spec = importlib.util.spec_from_file_location("lab16", os.path.join(HERE, "16_flex8dof_sac.py"))
lab16 = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(lab16)


def eval_model(run_dir, n, seed, output=None):
    from stable_baselines3 import SAC
    cfg = json.load(open(os.path.join(ROOT, run_dir, "config.json")))
    e = cfg["env"]
    env = lab16.make_env(e["residual"], e["w_energy"], e["payload_kg"], e["arm_bucket_pins"])
    model = SAC.load(os.path.join(ROOT, run_dir, "model.zip"), device="cpu")
    errs, energy, pump = [], [], []
    for s, tg in C.scenarios(seed, n):
        obs, _ = env.reset(options={"start": s, "target": tg})
        done = False
        ts, Xs, ps = [0.0], [env.x.copy()], [env.p]          # states on the 0.05 s control grid
        while not done:
            a, _ = model.predict(obs, deterministic=True)
            obs, _, term, trunc, _ = env.step(a)
            done = term or trunc
            ts.append(env.k*env.dt); Xs.append(env.x.copy()); ps.append(env.p)
        errs.append(abs(float(obs[2]))*env.p['L'][0]*100)
        energy.append(env.energy_J/1e3)
        W, V = PU.pump_terms(ts, np.array(Xs), ps)
        pump.append(e_pump_J({"W_pos_J": W, "vol_m3": V}) / 1e3)
    if output is not None:
        with open(output, "x", newline="") as moves:
            writer = csv.writer(moves)
            writer.writerow(["move","scenario_seed","w_energy","err_boomtip_cm","E_mech_kJ","E_pump_kJ"])
            for i,values in enumerate(zip(errs,energy,pump)):
                writer.writerow([i,seed,e["w_energy"],*values])
    er = np.array(errs)
    return dict(run=os.path.basename(run_dir.rstrip("/")), residual=e["residual"], seed=cfg["seed"],
                total_steps=json.load(open(os.path.join(ROOT, run_dir, "metrics.json"))).get("total_steps"),
                n=n, w_energy=e["w_energy"], err_mean_cm=float(er.mean()), err_p95_cm=float(np.percentile(er, 95)),
                miss20_pct=100*float(np.mean(er > 20)), E_mean_kJ=float(np.mean(energy)),
                E_pump_mean_kJ=float(np.mean(pump)))


@hydra.main(version_base=None, config_path="../configs", config_name="19_flex8dof_eval100")
def main(cfg: DictConfig):
    set_global_seed(cfg.seed)
    run = start_run(cfg.name, OmegaConf.to_container(cfg, resolve=True), seed=cfg.seed)
    out = os.path.join(ROOT, cfg.out_csv); summary = {}
    if os.path.exists(out):
        raise FileExistsError("Use a fresh out_csv for the v2 evaluation schema")
    for index,d in enumerate(cfg.models):
        r = eval_model(d, cfg.eval.n_scenarios, cfg.eval.scenario_seed, run.dir / f"moves_{index}.csv")
        new = not os.path.exists(out)
        with open(out, "a", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(r))
            if new:
                w.writeheader()
            w.writerow(r)
        print(r, flush=True)
        for k in ("err_mean_cm", "err_p95_cm", "miss20_pct", "E_mean_kJ", "E_pump_mean_kJ"):
            summary[f"{r['run']}_{k}"] = r[k]
    run.finish(summary)


if __name__ == "__main__":
    main()
