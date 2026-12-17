"""Lab 20b: mean +- std over seeds per controller, from the Lab 19 / 15 / 17 evaluation csvs.

Inputs (all on the same 100 unseen moves, seed 123):
  rl/19_flex8dof_eval100*.csv   one row per SAC model (columns run, residual, seed, err_mean_cm, ...)
  rl/15c_flex8dof_pd*.csv       per-move rows of the economical PD (variant, err_boomtip_cm, E_mech_kJ, E_pump_kJ)
  rl/17_flex8dof_bc*_eval100.csv per-move rows of the BC policy (same columns as 15)
Metrics per controller: err_mean_cm, miss20_pct, E_mean_kJ, E_pump_mean_kJ.

SAC: controllers sac_plain / sac_residual_w0.05 / sac_residual_w0.2 (final 100k-step models only); rows of one training seed are averaged first, then
mean and sample std (ddof 1) are taken over the seeds. PD and BC are single runs (no seeds), so their
std is nan. For the per-move csvs only the rows of --pd_variant (default baseline, 2286 kg constant)
are used, the payload of the SAC evaluation.

Usage (repo root):
  python rl/20b_seed_stats.py
  python rl/20b_seed_stats.py --sac rl/19_flex8dof_eval100_relief3236.csv --pd rl/15c_flex8dof_pd_new100_relief3236.csv --bc rl/17_flex8dof_bc_eval100_relief3236.csv --out rl/20b_seed_stats_relief3236.csv
Writes rl/20b_seed_stats.csv (or --out).
"""
import argparse
import csv
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
METRICS = ("err_mean_cm", "miss20_pct", "E_mean_kJ", "E_pump_mean_kJ")
ORDER = ("sac_plain", "sac_residual_w0.05", "sac_residual_w0.2", "pd", "bc")
FINAL_STEPS = "100000"   # same rule as rl/20_p1_summary.py: the 80k backup run is not used
# residual w_energy = 0.2 runs (not stored in the Lab 19 csv): the W02 set of rl/20_p1_summary.py
W02 = {"20261210-205947_16_flex8dof_sac_s0", "20261211-045336_16_flex8dof_sac_s1",
       "20261211-045336_16_flex8dof_sac_s2"}


def is_final(row):
    return str(row.get("total_steps", "")).strip() == FINAL_STEPS


def _f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float("nan")


def load_sac(path):
    """One entry per final SAC model (total_steps == 100000). Controller: plain, or residual with
    w_energy 0.2 (run id in W02) or 0.05 (all other residual runs). Seed = training seed."""
    rows = []
    with open(path, newline="") as fh:
        for r in csv.DictReader(fh):
            if not is_final(r):
                continue
            resid = str(r["residual"]).strip().lower() in ("true", "1")
            if not resid:
                ctrl = "sac_plain"
            else:
                weight = float(r.get("w_energy", .2 if r["run"] in W02 else .05))
                if weight not in (.05,.2):
                    raise ValueError("Unexpected residual weight")
                ctrl = f"sac_residual_w{weight:g}"
            rows.append(dict(controller=ctrl, seed=int(float(r["seed"])),
                             **{m: _f(r.get(m, "nan")) for m in METRICS}))
    return rows


def load_moves(path, controller, variant=None):
    """Per-move csv -> one run (seed 0): the metrics are means over the moves."""
    with open(path, newline="") as fh:
        moves = [r for r in csv.DictReader(fh) if variant is None or r.get("variant", variant) == variant]
    if not moves:
        raise ValueError(f"no rows in {path} for variant {variant!r}")
    err = np.array([_f(r["err_boomtip_cm"]) for r in moves])
    e_mech = np.array([_f(r["E_mech_kJ"]) for r in moves])
    e_pump = np.array([_f(r.get("E_pump_kJ", "nan")) for r in moves])
    return [dict(controller=controller, seed=0, err_mean_cm=float(err.mean()),
                 miss20_pct=100.0 * float(np.mean(err > 20.0)), E_mean_kJ=float(e_mech.mean()),
                 E_pump_mean_kJ=float(e_pump.mean()))]


def _nanmean(values):
    v = [x for x in values if not math.isnan(x)]
    return float(np.mean(v)) if v else float("nan")


def _mean_std(values):
    v = np.array(values, dtype=float)
    v = v[~np.isnan(v)]
    if len(v) == 0:
        return float("nan"), float("nan")
    mean = float(v.mean())
    std = float(v.std(ddof=1)) if len(v) >= 2 else float("nan")
    return mean, std


def stats(rows):
    """controller -> {n_seeds, <metric>_mean, <metric>_std}."""
    groups = {}
    for r in rows:
        groups.setdefault(r["controller"], {}).setdefault(r["seed"], []).append(r)
    out = {}
    for ctrl, by_seed in groups.items():
        per_seed = {m: [] for m in METRICS}
        for seed in sorted(by_seed):
            for m in METRICS:
                per_seed[m].append(_nanmean([x[m] for x in by_seed[seed]]))
        res = {"n_seeds": len(by_seed)}
        for m in METRICS:
            mean, std = _mean_std(per_seed[m])
            res[f"{m}_mean"], res[f"{m}_std"] = mean, std
        out[ctrl] = res
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--sac", default="rl/19_flex8dof_eval100.csv")
    ap.add_argument("--pd", default="rl/15c_flex8dof_pd_new100.csv")
    ap.add_argument("--bc", default="rl/17_flex8dof_bc_eval100.csv")
    ap.add_argument("--pd_variant", default="baseline")
    ap.add_argument("--out", default="rl/20b_seed_stats.csv")
    a = ap.parse_args(argv)
    rows = []
    if a.sac:
        rows += load_sac(os.path.join(ROOT, a.sac))
    if a.pd:
        rows += load_moves(os.path.join(ROOT, a.pd), "pd", a.pd_variant)
    if a.bc:
        rows += load_moves(os.path.join(ROOT, a.bc), "bc")
    out = stats(rows)
    cols = ["controller", "n_seeds"] + [f"{m}_{s}" for m in METRICS for s in ("mean", "std")]
    with open(os.path.join(ROOT, a.out), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for ctrl in [c for c in ORDER if c in out] + [c for c in out if c not in ORDER]:
            w.writerow([ctrl, out[ctrl]["n_seeds"]] + [f"{out[ctrl][f'{m}_{s}']:.6g}" for m in METRICS for s in ("mean", "std")])
    return out


if __name__ == "__main__":
    main()
