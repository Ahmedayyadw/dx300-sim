"""Lab 17: behaviour cloning of the economical PD on the 8-DOF full upper-body model.

mode=data   record the economical PD (dx300sim/flex8dof_ctrl.py, with estimator) acting in FlexBoomEnv:
            random start/target (BoomEnvReal ranges) and a random constant payload per episode.
            Saves obs [q2, qd2, e] and action u (the PD torque as a fraction of the relief torque).
mode=train  fit an MLP obs -> u (MSE), torch, CPU, a few minutes.
mode=eval   the BC policy on the unseen moves (seed 123), boom-tip error and E_mech as Lab 15c / 16.
The BC policy sees only [q2, qd2, e] (no payload estimate), as the boom labs' BC.

Usage (repo root):
  python rl/17_flex8dof_bc.py mode=data
  python rl/17_flex8dof_bc.py mode=train
  python rl/17_flex8dof_bc.py mode=eval
"""
import multiprocessing as mp
import os
import sys
import time

import hydra
import numpy as np
from omegaconf import DictConfig, OmegaConf

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [HERE, ROOT]

from dx300sim import flex8dof as F  # noqa: E402
from dx300sim import flex8dof_ctrl as C  # noqa: E402
from dx300sim import flex8dof_pump as PU  # noqa: E402
from dx300sim.flex8dof_env import FlexBoomEnv  # noqa: E402
from dx300sim.runlog import set_global_seed, start_run  # noqa: E402
from lab09_common import e_pump_J  # noqa: E402


def pd_episode(job):
    seed, payload = job
    env = FlexBoomEnv(payload_kg=payload)
    obs, _ = env.reset(seed=seed)
    pd = C.EconomicalPD(env.p, estimator=True); pd.reset()
    O, U = [], []
    for _ in range(env.max_steps):
        tau = pd(env.x, env.target, env.p)
        tmin, tmax = F.relief_limits(env.x[:4], env.p)
        u = float(np.clip(tau/tmax[1] if tau >= 0 else -tau/tmin[1], -1, 1))
        O.append(obs); U.append(u)
        obs, _, _, _, info = env.step(np.array([u], dtype=np.float32))
        pd.measured(info["tau_cyl"])
    return np.array(O, np.float32), np.array(U, np.float32)


def mlp(hidden):
    import torch.nn as nn
    layers, n = [], 3
    for h in hidden:
        layers += [nn.Linear(n, h), nn.ReLU()]; n = h
    layers += [nn.Linear(n, 1), nn.Tanh()]
    return nn.Sequential(*layers)


@hydra.main(version_base=None, config_path="../configs", config_name="17_flex8dof_bc")
def main(cfg: DictConfig):
    set_global_seed(cfg.seed)
    run = start_run(f"{cfg.name}_{cfg.mode}", OmegaConf.to_container(cfg, resolve=True), seed=cfg.seed)
    t0 = time.time()
    if cfg.mode == "data":
        rng = np.random.default_rng(cfg.seed)
        jobs = [(int(rng.integers(1 << 31)), float(rng.uniform(*cfg.data.payload_range)))
                for _ in range(cfg.data.episodes)]
        with mp.Pool(cfg.data.workers) as pool:
            eps = pool.map(pd_episode, jobs)
        O = np.concatenate([e[0] for e in eps]); U = np.concatenate([e[1] for e in eps])
        os.makedirs(os.path.dirname(os.path.join(ROOT, cfg.data.out)), exist_ok=True)
        np.savez_compressed(os.path.join(ROOT, cfg.data.out), obs=O, act=U)
        m = {"transitions": int(len(U)), "u_mean": float(U.mean()), "u_abs_max": float(np.abs(U).max())}
    elif cfg.mode == "train":
        import torch
        d = np.load(os.path.join(ROOT, cfg.data.out))
        X = torch.tensor(d["obs"]); Y = torch.tensor(d["act"]).unsqueeze(1)
        net = mlp(cfg.train.hidden); opt = torch.optim.Adam(net.parameters(), lr=cfg.train.lr)
        g = torch.Generator().manual_seed(cfg.seed)
        for ep in range(cfg.train.epochs):
            perm = torch.randperm(len(X), generator=g); tot = 0.0
            for i in range(0, len(X), cfg.train.batch):
                b = perm[i:i + cfg.train.batch]
                loss = ((net(X[b]) - Y[b])**2).mean()
                opt.zero_grad(); loss.backward(); opt.step(); tot += float(loss)*len(b)
            if ep % 10 == 0 or ep == cfg.train.epochs - 1:
                print(f"epoch {ep:3d} mse {tot/len(X):.5f}")
        torch.save(net.state_dict(), os.path.join(ROOT, cfg.train.out))
        m = {"mse": tot/len(X), "transitions": int(len(X))}
    else:
        import torch
        net = mlp(cfg.train.hidden); net.load_state_dict(torch.load(os.path.join(ROOT, cfg.train.out)))
        env = FlexBoomEnv(payload_kg=cfg.eval.payload_kg); errs, E, EP, rows = [], [], [], []
        for i, (s, tg) in enumerate(C.scenarios(cfg.eval.scenario_seed, cfg.eval.n_scenarios)):
            obs, _ = env.reset(options={"start": s, "target": tg}); done = False
            ts, Xs, ps = [0.0], [env.x.copy()], [env.p]          # states on the 0.05 s control grid
            while not done:
                with torch.no_grad():
                    a = net(torch.tensor(obs).unsqueeze(0)).numpy()[0]
                obs, _, term, trunc, _ = env.step(a); done = term or trunc
                ts.append(env.k*env.dt); Xs.append(env.x.copy()); ps.append(env.p)
            err = abs(float(obs[2]))*env.p['L'][0]*100
            W, V = PU.pump_terms(ts, np.array(Xs), ps)
            e_pump = e_pump_J({"W_pos_J": W, "vol_m3": V}) / 1e3
            errs.append(err); E.append(env.energy_J/1e3); EP.append(e_pump)
            rows.append(dict(payload_kg=cfg.eval.payload_kg, move=i, start_deg=float(np.degrees(s)),
                             target_deg=float(np.degrees(tg)), err_boomtip_cm=err,
                             E_mech_kJ=env.energy_J/1e3, E_pump_kJ=float(e_pump)))
        if cfg.eval.get("out_csv"):
            import csv
            with open(os.path.join(ROOT, cfg.eval.out_csv), "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
        e = np.array(errs)
        m = {"err_mean_cm": float(e.mean()), "err_p95_cm": float(np.percentile(e, 95)),
             "miss20_pct": 100*float(np.mean(e > 20)), "E_mean_kJ": float(np.mean(E)),
             "E_pump_mean_kJ": float(np.mean(EP))}
    m["wall_s"] = round(time.time() - t0, 1)
    run.finish(m)
    print(m)


if __name__ == "__main__":
    main()
