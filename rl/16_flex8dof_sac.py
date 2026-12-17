"""Lab 16: plain SAC on the boom of the 8-DOF full upper-body model. Training runs in YOUR terminal.

Env: dx300sim/flex8dof_env.py (FlexBoomEnv, BoomEnvReal interface, friction + flow limit + relief).
Evaluation: unseen moves of rl/lab09_common.py NEW (seed 123), boom-tip error and E_mech as Lab 15c.
About 15-30 ms per env step on a laptop CPU, so 100k steps take roughly 1 h (estimate, not measured).

Usage (repo root):
  python rl/16_flex8dof_sac.py                          smoke test, 2,000 steps
  python rl/16_flex8dof_sac.py train.steps=100000 seed=0
  python rl/16_flex8dof_sac.py -m train.steps=100000 seed=0,1,2
  residual SAC (paper's learner): add  env.residual=true env.w_energy=0.03
  in two parts:  train.steps=50000 seed=1  then  train.steps=50000 seed=1 train.resume=runs/<id>/model.zip
"""
import os
import sys
import time

from pathlib import Path

import hydra
import numpy as np
from omegaconf import DictConfig, OmegaConf

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]

from dx300sim import flex8dof_ctrl as C  # noqa: E402
from dx300sim.flex8dof_env import FlexBoomEnv, FlexBoomResidualEnv  # noqa: E402
from dx300sim.runlog import set_global_seed, start_run  # noqa: E402


def buffer_path(model):
    """Fail closed on old policy-only snapshots. This is not exact mid-episode resume."""
    path = Path(model)
    if path.name == "model.zip":
        result = path.with_name("replay_buffer.pkl")
    elif path.name.startswith("sac_") and path.name.endswith("_steps.zip"):
        result = path.with_name("sac_replay_buffer_" + path.stem[4:] + ".pkl")
    else:
        raise ValueError("Unknown checkpoint layout")
    if not result.is_file():
        raise FileNotFoundError(result)
    return result


def make_env(residual, w_energy, payload_kg, arm_bucket_pins=True):
    cls = FlexBoomResidualEnv if residual else FlexBoomEnv
    return cls(w_energy=w_energy, payload_kg=payload_kg, arm_bucket_pins=arm_bucket_pins)


def evaluate(model, n, seed, w_energy, payload_kg, residual=False, arm_bucket_pins=True):
    env = make_env(residual, w_energy, payload_kg, arm_bucket_pins)
    errs, energy = [], []
    for s, tg in C.scenarios(seed, n):
        obs, _ = env.reset(options={"start": s, "target": tg})
        done = False
        while not done:
            a, _ = model.predict(obs, deterministic=True)
            obs, _, term, trunc, _ = env.step(a)
            done = term or trunc
        errs.append(abs(float(obs[2]))*env.p['L'][0]*100)
        energy.append(env.energy_J/1e3)
    e = np.array(errs)
    return {"err_mean_cm": float(e.mean()), "miss20_pct": 100*float(np.mean(e > 20)),
            "E_mean_kJ": float(np.mean(energy))}


@hydra.main(version_base=None, config_path="../configs", config_name="16_flex8dof_sac")
def main(cfg: DictConfig):
    from stable_baselines3 import SAC

    set_global_seed(cfg.seed)
    run = start_run(cfg.name, OmegaConf.to_container(cfg, resolve=True), seed=cfg.seed)
    env = make_env(cfg.env.residual, cfg.env.w_energy, cfg.env.payload_kg, cfg.env.arm_bucket_pins)
    env.reset(seed=cfg.seed)
    from stable_baselines3.common.callbacks import CheckpointCallback

    resume = cfg.train.get("resume")
    if resume:   # continue a run: its model.zip (or a checkpoint) + the replay buffer saved next to it
        model = SAC.load(resume, env=env, device=cfg.train.device)
        model.load_replay_buffer(str(buffer_path(resume)))
        print(f"resumed from {resume} at {model.num_timesteps} steps")
    else:
        model = SAC("MlpPolicy", env, device=cfg.train.device, seed=cfg.seed, verbose=1)
    ckpt = CheckpointCallback(save_freq=cfg.train.get("ckpt_every", 10000), save_path=str(run.dir / "ckpt"),
                              name_prefix="sac", save_replay_buffer=True)
    t0 = time.time()
    model.learn(total_timesteps=cfg.train.steps, callback=ckpt,   # steps added in THIS run
                reset_num_timesteps=not resume)
    train_s = time.time() - t0
    m = evaluate(model, cfg.eval.n_scenarios, cfg.eval.scenario_seed, cfg.env.w_energy, cfg.env.payload_kg,
                 cfg.env.residual, cfg.env.arm_bucket_pins)
    model.save(str(run.dir / "model"))
    model.save_replay_buffer(str(run.dir / "replay_buffer"))   # lets a later run resume
    m["total_steps"] = int(model.num_timesteps)
    m["train_s"] = round(train_s, 1)
    if resume:
        m["resumed_from"] = resume
    run.finish(m)
    print(f"{run.run_id}: {m} -> {run.dir}")


if __name__ == "__main__":
    main()
