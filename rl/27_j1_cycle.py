"""J1 L27 scaffold. Default verifies the zero residual against the L26 ledger."""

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
    from stable_baselines3 import SAC

    set_global_seed(cfg.seed)
    env = CycleEnv(cfg)
    reference = OmegaConf.load(cfg.reference_file)
    del reference.hydra
    snapshot = OmegaConf.create(OmegaConf.to_container(cfg, resolve=True))
    snapshot.reference_snapshot = reference
    snapshot.checks = OmegaConf.load(cfg.settings_file)
    run = start_run(cfg.name, snapshot, seed=cfg.seed)
    model = SAC(
        cfg.train.policy,
        env,
        device=cfg.train.device,
        seed=cfg.seed,
        buffer_size=cfg.train.buffer_size,
        verbose=0,
    )
    obs, _ = env.reset(seed=cfg.seed)
    # Smoke test only. No policy action is scored without training.
    trial, _ = model.predict(obs, deterministic=True)
    assert env.action_space.contains(trial)
    if cfg.train.steps > 0:
        model.learn(total_timesteps=cfg.train.steps)
        model.save(run.dir / "model.zip")
        obs, _ = env.reset(seed=cfg.seed)
    trace = []
    for i in range(env.n):
        action = model.predict(obs, deterministic=True)[0] if cfg.train.steps else np.zeros(1)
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
    if not cfg.train.steps:
        ref = np.genfromtxt("rl/j1_l26.csv", delimiter=",", names=True, encoding="utf8", dtype=None)
        row = ref[
            (ref["soil"] == cfg.soil)
            & (ref["controller"] == "pd")
            & (ref["output_ms"] == min(ref["output_ms"]))
        ]
        assert len(row) == 1
        np.testing.assert_allclose(
            [info["drive_kJ"], info["collected_kg"]],
            [row["drive_kJ"][0], row["payload_kg"][0]],
            rtol=1e-6,
        )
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
