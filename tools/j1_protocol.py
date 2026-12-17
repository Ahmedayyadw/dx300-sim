"""L27 software candidate. Full training on hold. Pilot archives use d2fd802."""

import argparse
import json
import random
from pathlib import Path

import gymnasium as gym
import numpy as np
import pandas as pd
import torch
from omegaconf import OmegaConf
from stable_baselines3 import SAC

from dx300sim import runlog
from dx300sim.j1_cycle_env import CycleEnv


def config():
    c = OmegaConf.merge(
        *(OmegaConf.load(f"configs/27_j1_{name}.yaml") for name in ("cycle", "protocol"))
    )
    del c.hydra
    c.reference_snapshot = OmegaConf.load(c.reference_file)
    del c.reference_snapshot.hydra
    c.settings = OmegaConf.load(c.settings_file)
    return c


def score(c, error, work):
    return -((error / c.angle_rad) ** 2 + work * c.holds / c.drive_kJ)


def matches_shared_load(c, initial, final):
    """Check against the common dig before policy actions, including varied resets."""
    return initial > 0 and np.isclose(final, initial, rtol=c.mass_rtol, atol=0)


def plateau(c, series):
    last = series[-c.window :]
    cost = np.array([v for v, _ in last])
    return bool(
        len(last) == c.window and all(ok for _, ok in last) and np.ptp(cost) <= c.span * cost.mean()
    )


class Protocol(gym.Wrapper):
    def __init__(self, c):
        super().__init__(CycleEnv(c))
        self.cfg = c
        self.scale = c.authority
        dig = [
            self.env.ref.segment_at(i * self.env.dt + 1e-9)["name"] == "dig"
            for i in range(self.env.n)
        ]
        self.prefix = sum(dig)
        self.decisions = self.env.n - self.prefix
        if dig != sorted(dig, reverse=True) or self.decisions <= 0:
            raise ValueError("Only a common initial dig segment is supported")
        if not 0 < self.scale <= 1 or self.env.n != c.holds:
            raise ValueError("Reference mismatch")
        self.history = []

    def reset(self, **kwargs):
        self.trace = []
        obs, info = self.env.reset(**kwargs)
        self.reset_rng = self.env.reset_rng
        for _ in range(self.prefix):
            obs, _, _, _, _ = self._advance(np.zeros(1))
        self.shared_kg = self.env.soil.m_s
        return obs, dict(info, shared_holds=self.prefix, shared_kJ=self.env.work)

    def step(self, action):
        if not self.action_space.contains(np.asarray(action, dtype=np.float32)):
            raise ValueError("Invalid residual")
        return self._advance(action)

    def _advance(self, action):
        prev = self.env.work
        obs, old, done, trunc, info = self.env.step(self.scale * np.asarray(action))
        work = info["drive_kJ"] - prev
        err = info["boom_error_rad"]
        reward = score(self.cfg, err, work)
        if not np.isfinite(obs).all() or not np.isfinite(reward):
            raise RuntimeError("Nonfinite state or reward")
        self.trace.append(
            dict(
                t_s=self.env.i * self.env.dt,
                action=float(action[0]),
                reward=reward,
                legacy=old,
                step_kJ=work,
                **info,
            )
        )
        if done:
            frame = pd.DataFrame(self.trace)
            self.history.append(
                dict(
                    soil=self.cfg.soil,
                    steps=len(frame),
                    reward=frame.reward.sum(),
                    legacy=frame.legacy.sum(),
                    rms_rad=np.sqrt(np.mean(frame.boom_error_rad**2)),
                    terminal_rad=abs(err),
                    drive_kJ=self.env.work,
                    payload_kg=info["collected_kg"],
                    shared_kg=self.shared_kg,
                    peak_ratio=frame.pressure_ratio.max(),
                    violation_holds=int((frame.pressure_ratio > 1).sum()),
                )
            )
        return obs, float(reward), done, trunc, info


def evaluate(model, c, folder, soil):
    cfg = OmegaConf.merge(c, {"soil": soil})
    env = Protocol(cfg)
    obs, _ = env.reset(seed=c.seed)
    for i in range(env.decisions):
        a = model.predict(obs, deterministic=True)[0]
        obs, _, done, trunc, _ = env.step(a)
        if trunc or done != (i == env.decisions - 1):
            raise RuntimeError("Unexpected terminal state")
    pd.DataFrame(env.trace).to_csv(folder / f"{soil}.csv", index=False)
    return env.history[-1]


def runtime(model):
    """Actual SB3 values, including train frequency units."""
    if model.train_freq.unit.value != "step":
        raise ValueError("Expected step frequency")
    return dict(
        gamma=model.gamma,
        batch_size=model.batch_size,
        tau=model.tau,
        learning_starts=model.learning_starts,
        learning_rate=model.learning_rate,
        ent_coef=model.ent_coef,
        train_freq=model.train_freq.frequency,
        gradient_steps=model.gradient_steps,
    )


def build_sac(c, env):
    model = SAC(
        c.train.policy,
        env,
        seed=c.seed,
        device=c.train.device,
        buffer_size=c.train.buffer_size,
        **c.sac,
    )
    if runtime(model) != dict(c.sac):
        raise ValueError("Instantiated SAC differs from configuration")
    return model


def save_boundary(folder, model, env, c):
    # SB3 auto-resets after terminal. Recreate that reset from its *entry* state.
    model.save(folder / "model.zip")
    model.save_replay_buffer(folder / "buffer.pkl")
    torch.save(
        (
            random.getstate(),
            np.random.get_state(),
            torch.get_rng_state(),
            env.reset_rng,
            env.action_space.np_random.bit_generator.state,
        ),
        folder / "rng.pt",
    )
    (folder / "protocol.json").write_text(json.dumps(OmegaConf.to_container(c, resolve=True)))
    (folder / "runtime.json").write_text(json.dumps(runtime(model), indent=2))


def restore(folder, env, c):
    if json.loads((folder / "protocol.json").read_text()) != OmegaConf.to_container(
        c, resolve=True
    ):
        raise ValueError("Changed checkpoint protocol")
    model = SAC.load(folder / "model.zip", env=env, device=c.train.device)
    model.load_replay_buffer(folder / "buffer.pkl")
    # Only restore locally created, trusted run files.
    if runtime(model) != dict(c.sac) or c.train.device != "cpu":
        raise ValueError("Unverified runtime or device")
    py, np_state, state, before_reset, action_rng = torch.load(
        folder / "rng.pt", weights_only=False
    )
    random.setstate(py)
    np.random.set_state(np_state)
    torch.set_rng_state(state)
    # Clear the pending reseed from SAC.load before the next automatic reset.
    model.get_env()._seeds = [None]
    env.unwrapped.np_random.bit_generator.state = before_reset
    env.action_space.np_random.bit_generator.state = action_rng
    return model


def train(c, resume=None):
    if c.full:
        raise RuntimeError("L27 HOLD pending Gate 2 and an approved frozen plant")
    runlog.set_global_seed(c.seed)
    torch.set_num_threads(1)
    env = Protocol(c)
    obs, _ = env.reset(seed=c.seed)
    series = []
    if resume:
        model = restore(resume, env, c)
        series = json.loads((resume / "progress.json").read_text())
    else:
        model = build_sac(c, env)
    block = c.block if c.full else c.pilot_cycles
    total = c.cycles if c.full else c.pilot_cycles
    start = model.num_timesteps // env.decisions
    if (
        total % block
        or start >= total
        or model.num_timesteps != len(series) * block * env.decisions
    ):
        raise ValueError("Invalid or finished checkpoint")
    run = runlog.start_run("j1_protocol", c, c.seed)
    print(run.dir, flush=True)
    (run.dir / "parent.txt").write_text(str(resume))
    for end in range(start + block, total + 1, block):
        folder = run.dir / f"episode_{end:04d}"
        folder.mkdir()
        model.learn(total_timesteps=block * env.decisions, reset_num_timesteps=False)
        assert model.num_timesteps == end * env.decisions and len(env.history) == block
        pd.DataFrame(env.history).to_csv(folder / "training.csv", index=False)
        env.history.clear()
        save_boundary(folder, model, env, c)
        reloaded = restore(folder, Protocol(c), c)
        np.testing.assert_array_equal(
            model.predict(obs, deterministic=True)[0], reloaded.predict(obs, deterministic=True)[0]
        )
        assert reloaded.replay_buffer.size() == model.replay_buffer.size()
        result = evaluate(reloaded, c, folder, c.soil)
        ok = bool(
            result["violation_holds"] == 0
            and result["terminal_rad"] <= c.terminal_rad
            and matches_shared_load(c, result["shared_kg"], result["payload_kg"])
        )
        series.append((-float(result["reward"]), ok))
        results = [result]
        if end == total and c.full:
            results.extend(evaluate(reloaded, c, folder, soil) for soil in c.holdout)
        pd.DataFrame(results).to_csv(folder / "evaluation.csv", index=False)
        (folder / "progress.json").write_text(json.dumps(series))
        print(end, result, flush=True)
    run.finish(
        dict(
            steps=model.num_timesteps,
            converged=c.full and plateau(c, series),
            reward=float(result["reward"]),
        )
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--full", action="store_true")
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--resume", type=Path)
    args = parser.parse_args()
    cfg = config()
    if args.seed not in cfg.seeds:
        parser.error("Unknown seed")
    cfg.full = args.full
    cfg.seed = args.seed
    train(cfg, args.resume)
