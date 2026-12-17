"""Paired B1 changing-load diagnostics with unchanged historical model equations."""

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from omegaconf import OmegaConf

from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_dyn as D
from dx300sim import runlog
from tools.j1_b1 import KINDS, baseline
from tools.j1_checks import write
from tools.j1_link import case, observation


def settled(error, band, dt):
    outside = np.flatnonzero(np.abs(error) > band)
    first = outside[-1] + 1 if len(outside) else 0
    return first * dt if first < len(error) else np.nan


def tare_plant(p, payload, factor):
    return C.with_payload(p, payload, base_bucket=(p["m"][2] - payload) * factor)


class Audit:
    def __init__(self, cfg, variant, noise, scale):
        self.initial, self.final = cfg.payloads[variant]
        self.rng = np.random.default_rng(cfg.seed)
        self.noise = noise
        self.mass_mode = cfg.get("mass_mode", False)
        self.scale = 1.0 if self.mass_mode else scale
        self.tare_factor = scale if self.mass_mode else 1.0
        self.windows = []

    def perturb(self, p):
        # Keep controller at nominal geometry, perturb physical COM only.
        plant = dict(p, lc=p["lc"] * self.scale)
        plant["P"] = D.params_vector(plant)
        if self.mass_mode:
            return tare_plant(plant, self.initial, self.tare_factor)
        return plant

    def observe(self, t, x, mass, estimate, request, raw, link, applied, plant, nominal):
        factor = 1 + self.noise * self.rng.normal()
        a, b = observation(x, t, factor * link, nominal)
        self.windows.append((t, x, mass, estimate, request, raw, link, applied, a, b, factor))
        return factor

    def summarize(self, cfg, row, variant, folder):
        t, x, mass, est, cmd, raw, link, applied, a, b, factor = map(np.asarray, zip(*self.windows))
        path = folder / "_".join(
            map(
                str,
                [
                    row["controller"],
                    row["move"],
                    variant,
                    row["mode"],
                    self.noise,
                    self.scale,
                    self.tare_factor,
                ],
            )
        )
        np.savez_compressed(
            str(path) + ".npz",
            t=t,
            x=x,
            mass=mass,
            estimate=est,
            command=cmd,
            raw=raw,
            link=link,
            applied=applied,
            leverage=a,
            residual=b,
            factor=factor,
        )
        old = next(
            r
            for r in history(row["controller"])
            if r["variant"] == variant and int(r["move"]) == row["move"]
        )
        start, target = np.radians([float(old["start_deg"]), float(old["target_deg"])])
        err = (x[:, :, 1] - target) * np.sign(target - start)
        diff = est - mass
        dt = cfg.move.dt
        post = t[:, 0] >= cfg.switch_s
        signed = np.r_[err[:, 0], err[-1, -1]]
        p = F.params()
        bore, rod = p["cyl"][0, :2]
        arm = np.array([F.boom_cyl(q, p)[1] for q in x[:, :, 1].flat]).reshape(link.shape)
        force = link / arm
        bar = force / (np.pi / 4 * (bore**2 - (force < 0) * rod**2)) / 1e5
        row.update(
            variant=variant,
            noise_sd=self.noise,
            lc_factor=self.scale,
            delta_historical_kJ=row["absolute_boom_work_kJ"] - float(old["E_mech_kJ"]),
            delta_historical_cm=row["tip_error_cm"] - float(old["err_boomtip_cm"]),
            post_rms_kg=np.sqrt(np.mean(diff[post] ** 2)),
            last_error_kg=diff[-1],
            min_abs_leverage=np.min(abs(a)),
            peak_impulse_defect_Nms=np.max(abs(b - a * mass)),
            overshoot_deg=np.degrees(max(0.0, err.max())),
            settled_s=settled(signed, cfg.settling_fraction * abs(target - start), dt),
            command_rms_kNm=np.sqrt(np.mean(cmd**2)) / 1000,
            min_bar=bar.min(),
            max_bar=bar.max(),
            peak_speed_rad_s=abs(x[:, :, 5]).max(),
        )
        if self.mass_mode:
            row["tare_factor"] = self.tare_factor
        return row


def history(kind):
    with open(f"rl/b1_{kind}_new100_variants_cap.csv") as f:
        return list(csv.DictReader(f))


def trial(job):
    cfg, kind, move, mode, variant, noise, scale, folder = job
    audit = Audit(cfg, variant, noise, scale)
    row = case((cfg, kind, move, mode, cfg.fine_s), audit)
    return audit.summarize(cfg, row, variant, folder)


if __name__ == "__main__":
    cfg = OmegaConf.load("configs/15_flex8dof_pd.yaml")
    del cfg.hydra
    cfg = OmegaConf.merge(
        cfg, OmegaConf.load("configs/j1_link.yaml"), OmegaConf.load("configs/j1_matrix.yaml")
    )
    cfg.scenarios = OmegaConf.load("configs/j1_checks.yaml").b1
    cfg.lc_factors = OmegaConf.load("configs/18_flex8dof_sensitivity.yaml").factors
    cfg.plant.relief_cap = True
    cfg.variants = list(cfg.payloads)
    cfg.ctrl.type = "paired"
    parser = argparse.ArgumentParser()
    parser.add_argument("--tare", action="store_true")
    cfg.mass_mode = parser.parse_args().tare
    name = "tare" if cfg.mass_mode else "matrix"
    cfg.out_csv = f"rl/j1_{name}.csv"
    base = baseline("pd", True)

    def travel(k):
        return float(base[k]["target_deg"]) - float(base[k]["start_deg"])

    cfg.moves = [max(base, key=travel), min(base, key=travel)]
    runlog.set_global_seed(cfg.seed)
    run = runlog.start_run("j1_" + name, cfg, cfg.seed)
    folder = Path("runs") / run.run_id
    folder.mkdir(exist_ok=True)
    conditions = (
        [(v, 0.0, 1.0) for v in cfg.variants]
        + [("baseline", cfg.noise_sd, 1.0)]
        + [("baseline", 0.0, s) for s in cfg.lc_factors]
    )
    if cfg.mass_mode:
        conditions = [("baseline", 0.0, s) for s in cfg.lc_factors]
    jobs = [
        (cfg, k, m, v, *c, folder)
        for c in conditions
        for k in KINDS
        for m in cfg.moves
        for v in cfg.modes
    ]
    with ProcessPoolExecutor(max_workers=cfg.workers) as pool:
        rows = list(pool.map(trial, jobs))
    write(name, rows)
    run.finish({"cases": len(rows)})
