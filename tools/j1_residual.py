"""R1 stress subset. Use saved L16 policy weights and the common B1 integrator."""

import hashlib
import io
import json
import zipfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from omegaconf import OmegaConf

from dx300sim import flex8dof as F
from dx300sim import runlog
from dx300sim.flex8dof_env import FlexBoomResidualEnv
from tools.j1_b1 import baseline
from tools.j1_checks import write
from tools.j1_link import case
from tools.j1_matrix import Audit


class Policy:
    def __init__(self, p, predict, seed):
        self.env = FlexBoomResidualEnv()
        self.env.reset(seed=seed)
        self.base = self.env.pd_base
        self.predict = predict
        self.dt = self.env.dt
        self.previous = None

    @property
    def m_hat(self):
        return self.base.m_hat

    def measured(self, torque):
        self.base.measured(torque)

    def __call__(self, x, target, p):
        if self.previous is not None:
            self.env.integ = float(
                np.clip(
                    self.env.integ + (target - x[1]) * self.dt,
                    -self.env.INTEG_CLIP,
                    self.env.INTEG_CLIP,
                )
            )
        self.previous = True
        self.env.x = x
        self.env.target = target
        action = float(self.predict(self.env._obs())[0])
        tau = self.base(x, target, p)
        low, high = F.relief_limits(x[:4], p)
        norm = tau / high[1] if tau >= 0 else -tau / low[1]
        u = float(np.float32(np.clip(np.clip(norm, -1, 1) + action, -1, 1)))
        return u * high[1] if u >= 0 else -u * low[1]


def evaluate(job):
    import torch
    from stable_baselines3 import SAC

    cfg, cp, folder = job
    torch.set_num_threads(1)
    path = Path(cp.path)
    training = json.loads(path.with_name("config.json").read_text())
    seed = training["seed"]
    assert training["env"]["residual"] and training["env"]["w_energy"] == cfg.w_energy
    data = path.read_bytes()
    assert hashlib.sha256(data).hexdigest() == cp.sha256
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        weights = torch.load(
            io.BytesIO(z.read("policy.pth")), map_location="cpu", weights_only=True
        )
    env = FlexBoomResidualEnv(w_energy=cfg.w_energy)
    env.reset(seed=seed)
    sac = SAC("MlpPolicy", env, seed=seed, device="cpu", buffer_size=1)
    sac.policy.load_state_dict(weights, strict=True)

    def policy(p):
        return Policy(p, lambda obs: sac.predict(obs, deterministic=True)[0], seed)

    conditions = [(v, 0.0, 1.0, False) for v in cfg.variants] + [
        ("baseline", cfg.noise_sd, 1.0, False)
    ]
    conditions += [("baseline", 0.0, f, tare) for f in cfg.lc_factors for tare in (False, True)]
    dest = folder / str(seed)
    dest.mkdir()
    rows = []
    for variant, noise, scale, mass_mode in conditions:
        cfg.mass_mode = mass_mode
        for move in cfg.moves:
            audit = Audit(cfg, variant, noise, scale)
            # PD rows provide common start and target only. No PD delta reported.
            row = case((cfg, "pd", move, "transmitted", cfg.fine_s), audit, factory=policy)
            audit.summarize(cfg, row, variant, dest)
            del row["delta_historical_cm"], row["delta_historical_kJ"]
            row.update(controller="residual_sac", policy_seed=seed, tare_factor=audit.tare_factor)
            rows.append(row)
    return rows


if __name__ == "__main__":
    cfg = OmegaConf.load("configs/15_flex8dof_pd.yaml")
    del cfg.hydra
    cfg = OmegaConf.merge(
        cfg, *(OmegaConf.load(f"configs/j1_{k}.yaml") for k in ("link", "matrix", "residual"))
    )
    cfg.scenarios = OmegaConf.load("configs/j1_checks.yaml").b1
    cfg.lc_factors = OmegaConf.load("configs/18_flex8dof_sensitivity.yaml").factors
    cfg.plant.relief_cap = True
    cfg.variants = list(cfg.payloads)
    cfg.ctrl.type = "residual_sac"
    cfg.modes = ["transmitted"]
    cfg.out_csv = "rl/j1_residual.csv"
    base = baseline("pd", True)

    def travel(k):
        return float(base[k]["target_deg"]) - float(base[k]["start_deg"])

    cfg.moves = [max(base, key=travel), min(base, key=travel)]
    runlog.set_global_seed(cfg.seed)
    run = runlog.start_run("j1_residual", cfg, cfg.seed)
    with ProcessPoolExecutor(max_workers=cfg.workers) as pool:
        rows = [
            r
            for group in pool.map(evaluate, [(cfg, c, run.dir) for c in cfg.checkpoints])
            for r in group
        ]
    write("residual", rows)
    run.finish({"cases": len(rows)})
