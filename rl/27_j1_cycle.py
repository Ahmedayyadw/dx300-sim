"""L27 zero-policy software check. No training. Pilot archives require d2fd802."""

import os
import sys

import hydra
import numpy as np
from omegaconf import DictConfig, OmegaConf

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]
from dx300sim.j1_cycle_env import CycleEnv  # noqa: E402
from dx300sim.runlog import set_global_seed, start_run  # noqa: E402


@hydra.main(version_base=None, config_path="../configs", config_name="27_j1_cycle")
def main(cfg: DictConfig):
    from tools.j1_protocol import build_sac, runtime

    if cfg.train.steps:
        raise RuntimeError("L27 HOLD. This entry point is for zero-action checks only.")

    set_global_seed(cfg.seed)
    env = CycleEnv(cfg)
    reference = OmegaConf.load(cfg.reference_file)
    del reference.hydra
    snapshot = OmegaConf.create(OmegaConf.to_container(cfg, resolve=True))
    snapshot.reference_snapshot = reference
    snapshot.checks = OmegaConf.load(cfg.settings_file)
    snapshot.sac = OmegaConf.load("configs/27_j1_protocol.yaml").sac
    model = build_sac(snapshot,env)
    snapshot.instantiated = runtime(model)
    run = start_run(cfg.name, snapshot, seed=cfg.seed)
    obs, _ = env.reset(seed=cfg.seed)
    # Smoke test only. No policy action is scored without training.
    trial, _ = model.predict(obs, deterministic=True)
    assert env.action_space.contains(trial)
    trace = []
    for i in range(env.n):
        action = np.zeros(1)
        obs, reward, done, truncated, info = env.step(action)
        trace.append(
            [
                env.dt * (i + 1),
                action[0],
                reward,
                info["boom_error_rad"],
                info["drive_kJ"],
                info["collected_kg"],
            ]
        )
        assert not truncated and done == (i + 1 == env.n)
    np.savetxt(
        run.dir / "cycle.csv",
        trace,
        delimiter=",",
        header="t_s,residual,reward,boom_error_rad,drive_kJ,collected_kg",
        comments="",
    )
    # Compare against an independent run on the same revised plant, never archived scores.
    from tools.j1_verify import compare_pd
    compare_pd(cfg,info["drive_kJ"],info["collected_kg"])
    metrics = dict(
        steps=env.n,
        trained_steps=cfg.train.steps,
        drive_kJ=float(info["drive_kJ"]),
        collected_kg=float(info["collected_kg"]),
    )
    run.finish(metrics)
    print(metrics)


if __name__ == "__main__":
    main()
